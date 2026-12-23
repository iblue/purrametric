//! Exposed ball stations of a closed corner and the finite rolls between them.

use super::*;

/// A connected set of stations. Ends name the station and section of each incident band,
/// in the order in which the incident ends were supplied. Indices are local until insertion.
pub(super) struct Envelope {
    pub(super) stations: Vec<SphereCorner>,
    pub(super) ends: Vec<(usize, f64)>,
    pub(super) ridges: Vec<Ridge>,
}

/// An interval on two active offsets. The end indices name the two balls that bound
/// the interval. Its springs lie on the two supports, in the order of the sections.
pub(super) struct Ridge {
    pub(super) ends: [usize; 2],
    supports: [FaceId; 2],
    band: Blended,
    length: f64,
}

/// The carrier, starting point for projection and local search region at the fan.
pub(super) type Supports = BTreeMap<FaceId, (BlendSupport, Vec2, Box2)>;

impl Envelope {
    /// A corner completed by one ball, including a corner of inherited rounds.
    pub(super) fn single((corner, ends): (SphereCorner, Vec<f64>)) -> Self {
        Self {
            stations: vec![corner],
            ends: ends.into_iter().map(|u| (0, u)).collect(),
            ridges: Vec::new(),
        }
    }

    /// Intersect triples of offsets. At each feasible centre, two active supports
    /// carry a branch exactly when one direction of their intersection enters
    /// all the other active half spaces. Pair the resulting incidences with the
    /// incoming runs and with one another. Each support must have a single arc
    /// between its neighbours in the normal fan at every ball.
    ///
    /// # Errors
    /// The corner is unresolved if an incoming section is missing or ambiguous,
    /// or the incidence graph cannot be closed with regular, connected rolls.
    pub(super) fn trace(
        vertex: VertexId,
        supports: &Supports,
        radius: f64,
        start: Vec3,
        incoming: impl Iterator<Item = [FaceId; 2]>,
        section: impl Fn(usize, &SphereCorner) -> Result<f64, BlendError>,
    ) -> Result<Self, BlendError> {
        let failed = || BlendError::Unsupported(BlendUnsupported::Vertex(vertex));
        let list: Vec<_> = supports.values().collect();
        let mut stations: Vec<SphereCorner> = Vec::new();
        for (i, a) in list.iter().enumerate() {
            for (j, b) in list.iter().enumerate().skip(i + 1) {
                for c in &list[j + 1..] {
                    let three = [*a, *b, *c].map(|(s, uv, region)| (s, *uv, *region));
                    let Ok(p) = BlendSupport::centre_touching(three, radius, start) else {
                        continue;
                    };
                    if stations
                        .iter()
                        .any(|s| p.coincides(s.sphere.frame().origin(), LINEAR_RESOLUTION))
                    {
                        continue;
                    }
                    if let Some(node) = SphereCorner::feasible(vertex, supports, radius, p, true)? {
                        stations.push(node);
                    }
                }
            }
        }
        let mut branches = BTreeMap::<[FaceId; 2], Vec<usize>>::new();
        for (i, station) in stations.iter().enumerate() {
            for pair in station.outgoing()? {
                branches.entry(pair).or_default().push(i);
            }
        }
        let mut ends = Vec::new();
        for mut pair in incoming {
            pair.sort_unstable();
            let nodes = branches.remove(&pair).ok_or_else(failed)?;
            let &[node] = nodes.as_slice() else {
                return Err(failed());
            };
            ends.push((node, section(ends.len(), &stations[node])?));
        }
        let mut ridges = Vec::new();
        let mut connected = pm_numerics::DisjointSets::new(stations.len());
        for (pair, nodes) in branches {
            let &[a, b] = nodes.as_slice() else {
                return Err(failed());
            };
            let band = Ridge::new(&stations, [a, b], pair, supports, radius)?;
            connected.union(a, b);
            ridges.push(band);
        }
        let components = connected.labels();
        if stations.is_empty() || components.iter().any(|&label| label != components[0]) {
            return Err(failed());
        }
        Ok(Self { stations, ends, ridges })
    }
}

impl SphereCorner {
    /// The active contacts at a triple intersection. A centre covered by an offset
    /// has no exposed normal cone. A single ball at a concave corner must touch all
    /// the supports.
    pub(super) fn feasible(
        vertex: VertexId,
        supports: &Supports,
        radius: f64,
        centre: Vec3,
        convex: bool,
    ) -> Result<Option<Self>, BlendError> {
        let failed = || BlendError::Unsupported(BlendUnsupported::Vertex(vertex));
        let mut touches = Vec::new();
        for (&face, (support, near, region)) in supports {
            let foot = support.distance(centre, *near, *region).map_err(|_| failed())?;
            match compare_with_tolerance(foot.distance, radius, LINEAR_RESOLUTION) {
                Comparison::Less => return Ok(None),
                Comparison::Within => touches.push((face, foot.point)),
                Comparison::Greater if convex => {}
                Comparison::Greater => return Ok(None),
            }
        }
        if touches.len() < CORNER_MIN_CHAINS {
            return Err(failed());
        }
        let mean = touches
            .iter()
            .map(|&(_, p)| p - centre)
            .fold(Vec3::ZERO, |sum, d| sum + d)
            .normalized()
            .ok_or_else(failed)?;
        let frame = Frame::new(centre, mean.any_perpendicular(), mean).ok_or_else(failed)?;
        Ok(Some(Self {
            vertex,
            sphere: Sphere::new(frame, radius),
            convex,
            touches,
            inherited: None,
            vanished: Vec::new(),
            flat: None,
        }))
    }

    /// The band must reach both contacts on the same ball. The axis of the
    /// oriented section points backwards along the path. From the terminal
    /// ball, travel into the band must clear the other active offsets.
    pub(super) fn receives(&self, band: &Blended, pair: [FaceId; 2], u: f64, k: usize) -> bool {
        let Ok((centre, contacts)) = band.ball_and_contacts(u) else {
            return false;
        };
        let Some(section) = band.cross_circle(u) else {
            return false;
        };
        let axis = section.frame().z();
        let travel = if k == 0 { -axis } else { axis };
        centre.coincides(self.sphere.frame().origin(), LINEAR_RESOLUTION)
            && (0..2).all(|s| self.touch(pair[s]).coincides(contacts[s], LINEAR_RESOLUTION))
            && self.touches.iter().all(|&(f, p)| {
                pair.contains(&f) || classify(travel.dot(p - centre), LINEAR_RESOLUTION) != Comparison::Greater
            })
    }

    /// Pairs on the boundary of the normal cone, in support order. An internal
    /// diagonal has contacts on both sides of its plane and carries no spring.
    fn outgoing(&self) -> Result<Vec<[FaceId; 2]>, BlendError> {
        let failed = || BlendError::CornerFailed(self.vertex);
        let mut pairs = Vec::new();
        let c = self.sphere.frame().origin();
        let mut degree = vec![0; self.touches.len()];
        for (i, &(a, x)) in self.touches.iter().enumerate() {
            for (j, &(b, y)) in self.touches.iter().enumerate().skip(i + 1) {
                let Some(tangent) = (x - c).cross(y - c).normalized() else {
                    continue;
                };
                let (mut positive, mut negative) = (false, false);
                for &(f, p) in &self.touches {
                    if f != a && f != b {
                        match classify(tangent.dot(p - c), LINEAR_RESOLUTION) {
                            Comparison::Within => {}
                            Comparison::Less => negative = true,
                            Comparison::Greater => positive = true,
                        }
                    }
                }
                if positive != negative {
                    pairs.push([a, b]);
                    degree[i] += 1;
                    degree[j] += 1;
                }
            }
        }
        if !degree.iter().all(|&d| d == 2) {
            return Err(failed());
        }
        Ok(pairs)
    }
}

impl Ridge {
    /// Build the band in planes normal to the chord between the centres.
    /// Both sections must return to the incident balls in the same orientation.
    fn new(
        stations: &[SphereCorner],
        ends: [usize; 2],
        mut faces: [FaceId; 2],
        supports: &Supports,
        radius: f64,
    ) -> Result<Self, BlendError> {
        let [a, b] = ends.map(|i| &stations[i]);
        let failed = || BlendError::CornerFailed(a.vertex);
        let start = a.sphere.frame().origin();
        let delta = b.sphere.frame().origin() - start;
        let length = delta.length();
        let travel = delta.normalized().ok_or_else(failed)?;
        let orientation = |s: &SphereCorner| {
            let [x, y] = faces.map(|f| s.touch(f) - s.sphere.frame().origin());
            let tangent = y.cross(x).normalized().ok_or_else(failed)?;
            Ok::<_, BlendError>(tangent.side_within(travel, length, LINEAR_RESOLUTION))
        };
        let direction = orientation(a)?;
        if direction != orientation(b)? {
            return Err(failed());
        }
        match direction {
            Comparison::Less => faces.swap(0, 1),
            Comparison::Within => return Err(failed()),
            Comparison::Greater => {}
        }
        let [(left, uv0, r0), (right, uv1, r1)] = faces.map(|f| &supports[&f]);
        let seeds = [
            left.distance(start, *uv0, *r0).map_err(|_| failed())?.uv,
            right.distance(start, *uv1, *r1).map_err(|_| failed())?.uv,
        ];
        // A roll without an incident Edge needs a direction from the centre
        // towards the shoulder. The two tangent planes meet in a line. Take
        // its intersection with the start plane and carry it along the chord.
        let plane = |p: Vec3, n: Vec3| {
            Frame::new(p, n, n.any_perpendicular())
                .map(Plane::new)
                .ok_or_else(failed)
        };
        let tangent = |f| {
            let p = a.touch(f);
            plane(p, (p - start).normalized().ok_or_else(failed)?)
        };
        let (origin, _) = tangent(faces[0])?
            .meeting_point(&tangent(faces[1])?, &plane(start, travel)?)
            .ok_or_else(failed)?;
        let planar = [left, right].iter().all(|s| matches!(s.surface(), Surface::Plane(_)));
        let band = Surface::blend_opening(
            left,
            right,
            &Arc::new(BlendSection::circular(Law::Constant(radius))),
            &Curve::Line(Line::new(origin, travel)),
            (0., length),
            planar,
            BlendStart::Section(0., seeds),
            None,
            None,
        )
        .map_err(|_| failed())?;
        // A ball must clear every other limiting offset throughout the
        // interval. The two active contacts are solved on the band itself.
        let span = Range::new(0., length);
        let minimum = radius - LINEAR_RESOLUTION;
        for (&face, (support, _, _)) in supports {
            let BlendSupport::Surface(surface, side) = support else {
                return Err(failed());
            };
            let Some(level) = surface.implicit() else {
                if faces.contains(&face) {
                    continue;
                }
                return Err(failed());
            };
            let clear = match band.spine() {
                Some(spine) => spine.proves_clearance(span, level, *side, minimum),
                None => band
                    .procedural()
                    .is_some_and(|fit| fit.centre_clearance(span, level, *side, minimum).is_ok()),
            };
            if !clear {
                return Err(failed());
            }
        }
        if band.band_folds(0., length).is_some() {
            return Err(failed());
        }
        if !a.receives(&band, faces, 0., 0) || !b.receives(&band, faces, length, 1) {
            return Err(failed());
        }
        Ok(Self {
            ends,
            supports: faces,
            band,
            length,
        })
    }
}

impl Builder<'_> {
    /// Close the two spring Curves by the actual sections at their common stations.
    /// The two spheres receive these same sections with the opposite Lane uses.
    ///
    /// # Errors
    /// The spring cannot be traced on its support or the interval has collapsed.
    pub(super) fn ridge_face(
        &mut self,
        ridge: &Ridge,
        stations: &[SphereCorner],
        index: usize,
        joints: &mut BTreeMap<(usize, usize), usize>,
    ) -> Result<SheetPiece, BlendError> {
        let [a, b] = ridge.ends.map(|n| &stations[n]);
        let failed = || BlendError::CornerFailed(a.vertex);
        let band = &ridge.band;
        let range = (0., ridge.length);
        let contacts = [
            band.contact(SupportSide::Left, range.0, range.1)
                .map_err(|_| failed())?,
            band.contact(SupportSide::Right, range.0, range.1)
                .map_err(|_| failed())?,
        ];
        let over = Range::new(range.0, range.1);
        for (s, contact) in contacts.iter().enumerate() {
            if short_contact(contact, range.0, range.1)
                || contact_intervals(
                    self.world,
                    ridge.supports[s],
                    contact,
                    over,
                    BlendCell::Corner(a.vertex),
                )?
                .any(|(_, on)| !on)
            {
                return Err(failed());
            }
        }
        if let Some(fit) = band.procedural() {
            let region = tight_band_region(band, [&contacts[0].on_blend, &contacts[1].on_blend], range);
            if !fit.on_its_tube(region, &fit.bounding_box(region), pm_geometry::TUBE_PROOF_HALVINGS) {
                return Err(failed());
            }
        }
        let mut corners = [[0; 2]; 2];
        for (k, (station, u)) in [(a, range.0), (b, range.1)].into_iter().enumerate() {
            for (s, contact) in contacts.iter().enumerate() {
                let p = station.touch(ridge.supports[s]);
                let tol = contact.tolerance() + p.dist(contact.curve.eval(u));
                if !on_support(self.world, (ridge.supports[s], contact.on_support.eval(u))) {
                    return Err(failed());
                }
                corners[k][s] = self.corners.add(p, tol, CornerOn::Nothing);
            }
        }
        let [left, right] = [0, 1].map(|s| {
            let contact = &contacts[s];
            self.contact_or_shared(
                &band.surface,
                contact,
                SheetCurveKind::Contact(ridge.supports[s], contact.on_support.clone()),
                range,
                corners.map(|pair| Some(pair[s])),
            )
        });
        let tol = larger_tolerance(contacts[0].tolerance(), contacts[1].tolerance());
        let [start, end] = [0, 1].map(|k| {
            let u = [range.0, range.1][k];
            let [lo, hi] = contacts.each_ref().map(|c| band.place_of(c.on_blend.eval(u), u).y);
            let curve = self.curves.len();
            self.curves.push(SheetCurve::between(
                band.cross_curve(u),
                [(lo, corners[k][0]), (hi, corners[k][1])],
                tol,
                SheetCurveKind::Cross,
            ));
            joints.insert((index, k), curve);
            SheetUse {
                curve,
                direction: Direction::Along,
                pcurve: band.cross(u),
                proven: None,
            }
        });
        let uses = [
            left,
            end,
            SheetUse {
                direction: right.direction.reversed(),
                ..right
            },
            SheetUse {
                direction: start.direction.reversed(),
                ..start
            },
        ];
        let facing = if band.normal_reversed {
            Facing::Inward
        } else {
            Facing::Outward
        };
        Ok(SheetPiece {
            cell: BlendCell::Corner(a.vertex),
            loops: vec![align_uses(&band.surface, &uses, &self.curves, facing)],
            surface: band.surface.clone(),
            facing,
            blend: BlendKind::Corner,
            contacts: Vec::new(),
        })
    }
}
