//! The ball of a corner that stands beyond the faces at its vertex: a corner of three blends whose radius is wider
//! than a face there, which goes on tangentially across a smooth edge.
//!
//! The ball is sought on the three faces at the vertex. Where it touches one of them outside its boundary, or on it,
//! beyond a smooth edge, it stands on the face across that edge, and is sought again with that face in its place, until
//! every touch lies inside its face. Each blend at the corner that rolled on the face left behind follows:
//!
//! | The edge of the blend | Then |
//! |---|---|
//! | runs up to the edge crossed, and its chain goes on there on the face across it | the corner takes the edge whole, and the next edge of the chain ends at the corner instead |
//! | runs up to the edge crossed, and its chain ends there | the corner takes the edge whole and ends at a flat face across the edge that continues it ([`FlatEnd`]), one per corner |
//! | the same, and the ball touches the edge crossed | the flat face stands at the end of the chain, along that edge |
//! | runs beside the edge crossed | its blend stands on the face across it from the start and passes the face left behind |
//! | runs beside the edge crossed, and the ball touches that edge | its blend stays on its face, whose edge its contact runs up to; the ball touches both faces there |

use super::*;
use pm_geometry::SupportFoot;

/// The flat side of a corner that has taken an edge whole at which its chain ends: no blend goes on from the ball there,
/// and the end face stands in the cross section through its centre, across the edge that continues the one taken.
///
/// Invariant: the plane runs through the centre of the ball and its touches on `faces`, its normal out of the material;
/// the place `on` lies in it. Established by [`Advanced::across_smooth_edges`].
#[derive(Clone, Copy, Debug)]
pub(in super::super) struct FlatEnd {
    /// The edge taken whole.
    pub(super) edge: EdgeId,
    /// Its vertex where the chain ends.
    pub(super) vertex: VertexId,
    /// Where the end face meets the sharp edge between `faces`: inside the edge that continues, or at the vertex.
    pub(super) on: CornerOn,
    /// The two faces the end face stands on.
    pub(super) faces: [FaceId; 2],
    /// Per face, the smooth edge at the vertex the end face meets it along.
    pub(super) along: [Option<EdgeId>; 2],
    /// The plane.
    pub(super) plane: Plane,
}

/// A flat side before the ball has come to rest.
struct FlatSide {
    edge: EdgeId,
    vertex: VertexId,
    /// The edge that continues, where the ball has moved past the vertex.
    next: Option<EdgeId>,
    faces: [FaceId; 2],
    along: [Option<EdgeId>; 2],
}

/// The corner with its ball at rest, after it has moved on across the smooth edges in its way.
pub(super) struct Advanced {
    /// The ends of blends at the corner as (piece, end), in the order in which they were given, without the one whose
    /// chain ends at the flat side.
    pub(super) here: Vec<(usize, usize)>,
    /// The pieces the corner takes whole.
    pub(super) consumed: Vec<usize>,
    /// The blends that stand on another face than before, by their piece.
    pub(super) moved: BTreeMap<usize, EdgeBlended>,
    /// The faces the ball touches: three, and those whose edge to one of them it touches.
    pub(super) supports: Supports,
    /// The centre of the ball.
    pub(super) centre: Vec3,
    /// The side where no blend goes on.
    pub(super) flat: Option<FlatEnd>,
}

/// What a corner is decided from, the same on its whole way.
#[derive(Clone, Copy)]
pub(super) struct CornerInputs<'a> {
    pub(super) world: &'a World,
    /// The chain and the edge of every piece.
    pub(super) edges: &'a [(usize, EdgeId)],
    /// The blend of every piece, in the same order.
    pub(super) blends: &'a [EdgeBlended],
    pub(super) options: &'a BlendOptions,
    pub(super) chains: &'a [Chain],
    pub(super) along: &'a Continuations,
}

/// A blend at the corner on its way.
struct Incoming {
    piece: usize,
    end: usize,
    /// The faces its ball stands on.
    on: [FaceId; 2],
    /// Per side the faces it has left behind, in this order.
    left: [Vec<FaceId>; 2],
}

/// Where the ball leaves a face.
struct Crossing {
    edge: EdgeId,
    beyond: FaceId,
    /// The place on the face beyond.
    place: Vec2,
    /// The ball touches the edge.
    touched: bool,
}

/// A corner on its way across smooth edges.
///
/// Invariant: `supports` holds three faces, and with those of `touched` all on which the blends `incoming` stand.
/// Established by [`Walk::from_vertex`], kept by [`Walk::cross`] where it succeeds.
struct Walk<'a> {
    inputs: CornerInputs<'a>,
    convex: bool,
    incoming: Vec<Incoming>,
    /// The three faces the ball is sought on.
    supports: Supports,
    /// The faces left behind that the ball touches on the edge it went over.
    touched: Supports,
    /// The faces left behind.
    behind: BTreeSet<FaceId>,
    /// Per face reached the edge the ball came over.
    entered: BTreeMap<FaceId, EdgeId>,
    consumed: Vec<usize>,
    flat: Option<FlatSide>,
}

impl Advanced {
    /// Moves the ball of `radius` at a corner across the smooth edges beyond which it stands, by the table of the
    /// module.
    ///
    /// # Parameters
    /// - `here`: the ends of the three blends at the corner, as (piece, end).
    /// - `supports`: the three faces at the vertex.
    /// - `radius`: the radius of every blend at the corner.
    /// - `start`: a place near the centre of the ball.
    ///
    /// # Returns
    /// The corner as it is where the ball touches every face inside its boundary. Empty where the corner does not
    /// advance, and where no ball or no blend stands on the faces reached: it is then decided on the faces at the vertex.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where the crossings of the way on a face with its boundary fail.
    ///
    /// # Cost
    /// Per edge crossed the solve for the ball and the crossings of a line in the parameter plane of the face; per
    /// blend that moves the fit of its surface over its edge.
    pub(super) fn across_smooth_edges(
        inputs: CornerInputs<'_>,
        here: &[(usize, usize)],
        supports: Supports,
        (radius, start): (f64, Vec3),
    ) -> Result<Option<Self>, BlendError> {
        let mut walk = Walk::from_vertex(inputs, here, supports);
        // Every step leaves a face for good: the loop ends after as many steps as the body has faces.
        loop {
            let Some((centre, touches)) = walk.ball(radius, start) else {
                return Ok(None);
            };
            let Some((face, crossing)) = walk.way_off(&touches, radius)? else {
                return Ok(walk.at_rest(centre));
            };
            if walk.cross(face, &crossing).is_none() {
                return Ok(None);
            }
        }
    }
}

impl Incoming {
    /// The blend of the piece at its end, on the faces it stands on.
    fn of(blends: &[EdgeBlended], (piece, end): (usize, usize)) -> Self {
        Self {
            piece,
            end,
            on: blends[piece].supports,
            left: blends[piece].passed.clone(),
        }
    }
}

impl<'a> Walk<'a> {
    /// The corner of the blends `here` with its ball on the faces at the vertex.
    fn from_vertex(inputs: CornerInputs<'a>, here: &[(usize, usize)], supports: Supports) -> Self {
        Self {
            inputs,
            convex: inputs.chains[inputs.edges[here[0].0].0].convex,
            incoming: here.iter().map(|&end| Incoming::of(inputs.blends, end)).collect(),
            supports,
            touched: Supports::new(),
            behind: BTreeSet::new(),
            entered: BTreeMap::new(),
            consumed: Vec::new(),
            flat: None,
        }
    }

    /// The centre of the ball of `radius` on the three faces, sought from `start`, and its foot on each; none where no
    /// ball touches the three.
    ///
    /// # Cost
    /// A solve in three unknowns and three projections onto a surface.
    fn ball(&self, radius: f64, start: Vec3) -> Option<(Vec3, Vec<(FaceId, SupportFoot)>)> {
        let three: Vec<_> = self
            .supports
            .values()
            .map(|(support, near, region)| (support, *near, *region))
            .collect();
        let centre = BlendSupport::centre_touching(three.try_into().ok()?, radius, start).ok()?;
        let touches = self
            .supports
            .iter()
            .map(|(&face, (support, near, region))| Some((face, support.distance(centre, *near, *region).ok()?)))
            .collect::<Option<_>>()?;
        Some((centre, touches))
    }

    /// The first face, in the order of `touches`, that the ball of `radius` leaves, and where.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where the crossings of the way on a face with its boundary fail.
    fn way_off(
        &self,
        touches: &[(FaceId, SupportFoot)],
        radius: f64,
    ) -> Result<Option<(FaceId, Crossing)>, BlendError> {
        let world = self.inputs.world;
        // The edges that bound the way: of the blends at the corner, those at the flat side, the one come over.
        let at_the_flat_side = self
            .flat
            .iter()
            .flat_map(|side| side.along.into_iter().chain([side.next]));
        let bounds: Vec<EdgeId> = self
            .incoming
            .iter()
            .map(|x| self.inputs.edges[x.piece].1)
            .chain(at_the_flat_side.flatten())
            .collect();
        for &(face, foot) in touches {
            let (_, near, _) = &self.supports[&face];
            let beside: Vec<EdgeId> = bounds
                .iter()
                .chain(self.entered.get(&face))
                .copied()
                .filter(|&edge| world.edge(edge).lane_in(face).is_some())
                .collect();
            if let Some(crossing) = way_off(world, (face, &beside), *near, (foot.uv, foot.point), radius)? {
                return Ok(Some((face, crossing)));
            }
        }
        Ok(None)
    }

    /// Moves the ball from `face` over the edge of `crossing`, and the blends with it, by the table of the module; none
    /// where the corner does not advance there: where the ball has been on the face beyond, where the blend may not go
    /// over that edge, at a flat side, and where a blend cannot follow.
    fn cross(&mut self, face: FaceId, crossing: &Crossing) -> Option<()> {
        let CornerInputs {
            world, options, along, ..
        } = self.inputs;
        let (over, beyond) = (world.edge(crossing.edge), crossing.beyond);
        if self.behind.contains(&beyond)
            || self.supports.contains_key(&beyond)
            || self.flat.as_ref().is_some_and(|side| side.faces.contains(&face))
            || !goes_over_smooth_edge(world, options, self.convex, (over, over.is_smooth()), face, along)
        {
            return None;
        }
        // The blend on the face whose edge runs up to the edge crossed, with the vertex they share.
        let ending = self.incoming.iter().enumerate().find_map(|(n, x)| {
            let edge = world.edge(self.inputs.edges[x.piece].1);
            let shared = edge.vertices().find(|w| over.vertices().any(|o| o.id() == w.id()))?;
            x.on.contains(&face).then(|| (n, shared.id()))
        });
        if let Some((n, vertex)) = ending {
            self.take_whole(n, vertex, face, crossing)?;
            if self
                .flat
                .as_ref()
                .is_some_and(|side| side.along.contains(&Some(over.id())))
            {
                return Some(());
            }
        }
        if !crossing.touched {
            for x in self.incoming.iter_mut().filter(|x| x.on.contains(&face)) {
                let side = usize::from(x.on[1] == face);
                x.on[side] = beyond;
                x.left[side].push(face);
            }
        }
        let former = self
            .supports
            .remove(&face)
            .expect("the ball left one of its three faces");
        if self.incoming.iter().any(|x| x.on.contains(&face)) {
            self.touched.insert(face, former);
        }
        self.behind.insert(face);
        self.entered.insert(beyond, over.id());
        let reached = support_near(world, beyond, crossing.place, self.convex);
        self.supports.insert(beyond, reached);
        let is_held = |f: &FaceId| self.supports.contains_key(f) || self.touched.contains_key(f);
        self.incoming.iter().flat_map(|x| &x.on).all(is_held).then_some(())
    }

    /// Takes the edge of the blend `n` whole, which ends at `vertex` on the edge of `crossing` where the ball leaves
    /// `face`: the next edge of its chain ends at the corner instead, or the corner gets its flat side. None where the
    /// next edge does not run on the face beyond, where the corner has a flat side already, and where no edge between
    /// the two faces of the flat side continues the edge taken.
    fn take_whole(&mut self, n: usize, vertex: VertexId, face: FaceId, crossing: &Crossing) -> Option<()> {
        let CornerInputs {
            world,
            edges,
            blends,
            chains,
            ..
        } = self.inputs;
        let Incoming { piece, end, on, .. } = self.incoming[n];
        let (chain, edge) = edges[piece];
        self.consumed.push(piece);
        if let Some((next, at_end)) = chains[chain].joined_to((edge, end == 0)) {
            let next = edges.iter().position(|&(_, y)| y == next)?;
            self.incoming[n] = Incoming::of(blends, (next, usize::from(at_end)));
            return blends[next].supports.contains(&crossing.beyond).then_some(());
        }
        if self.flat.is_some() {
            return None;
        }
        self.incoming.remove(n);
        let side = usize::from(on[1] == face);
        let (mut faces, mut along) = (on, [None; 2]);
        let next = if crossing.touched {
            along[side] = Some(crossing.edge);
            None
        } else {
            faces[side] = crossing.beyond;
            let continues = |y: &EdgeId| *y != edge && faces.iter().all(|&f| world.edge(*y).lane_in(f).is_some());
            Some(world.vertex(vertex).edges().map(|y| y.id()).find(continues)?)
        };
        self.flat = Some(FlatSide {
            edge,
            vertex,
            next,
            faces,
            along,
        });
        Some(())
    }

    /// The corner with its ball at rest at `centre`; none where a blend or the flat side does not stand there.
    ///
    /// # Cost
    /// Per blend that stands on another face than before the fit of its surface over its edge.
    fn at_rest(mut self, centre: Vec3) -> Option<Advanced> {
        self.supports.append(&mut self.touched);
        let flat = match &self.flat {
            Some(side) => Some(side.at_rest(self.inputs.world, &self.supports, centre)?),
            None => None,
        };
        let moved = self
            .incoming
            .iter()
            .filter(|x| x.on != self.inputs.blends[x.piece].supports)
            .map(|x| Some((x.piece, self.moved(x)?)))
            .collect::<Option<_>>()?;
        Some(Advanced {
            here: self.incoming.iter().map(|x| (x.piece, x.end)).collect(),
            consumed: self.consumed,
            moved,
            supports: self.supports,
            centre,
            flat,
        })
    }

    /// The blend of `x` over its edge on the faces it stands on now; none where no blend stands there.
    ///
    /// # Cost
    /// The fit of a blend surface over the edge.
    fn moved(&self, x: &Incoming) -> Option<EdgeBlended> {
        let CornerInputs {
            world,
            edges,
            blends,
            chains,
            along,
            ..
        } = self.inputs;
        let (chain, edge) = (&chains[edges[x.piece].0], edges[x.piece].1);
        let e = world.edge(edge);
        let end = if x.end == 0 { e.t0() } else { e.t1() };
        // The contacts on the faces left behind lie beside those on the faces reached, which go on from them
        // tangentially: their feet there start the solve.
        let seed = |side: usize| {
            let (support, near, region) = &self.supports[&x.on[side]];
            let from = [SupportSide::Left, SupportSide::Right][side];
            let contact = blends[x.piece].blended.contact_at(from, end).ok()?;
            Some(support.distance(contact, *near, *region).ok()?.uv)
        };
        let start = (end, [seed(0)?, seed(1)?]);
        let blended = blend_from_section(world, (edge, chain), x.on, start, (e.t0(), e.t1()), along).ok()?;
        let on = (x.on, x.left.clone());
        edge_blended(world, (edge, chain), blended, chain.run_outs[&edge], on, None).ok()
    }
}

impl FlatSide {
    /// The end face of this side for the ball at `centre`; none where its plane does not cut the edge that continues
    /// inside, away from its ends by the minimum size, and where the corner lies in the plane.
    ///
    /// # Cost
    /// The intersection of an edge with a plane.
    fn at_rest(&self, world: &World, supports: &Supports, centre: Vec3) -> Option<FlatEnd> {
        let mut touches = [Vec3::ZERO; 2];
        for (touch, face) in touches.iter_mut().zip(self.faces) {
            let (support, near, region) = &supports[&face];
            *touch = support.distance(centre, *near, *region).ok()?.point;
        }
        let normal = (touches[0] - centre).cross(touches[1] - centre).normalized()?;
        let vertex = world.vertex(self.vertex);
        // The other end of the edge taken whole is the corner: the material there is cut off.
        let taken = world.edge(self.edge);
        let corner = taken.vertices().find(|w| w.id() != self.vertex)?;
        let normal = match classify((corner.point() - centre).dot(normal), corner.tolerance()) {
            Comparison::Greater => normal,
            Comparison::Less => -normal,
            Comparison::Within => return None,
        };
        let plane = Plane::new(Frame::new(centre, normal, touches[0] - centre)?);
        let on = match self.next {
            None => CornerOn::Vertex(self.vertex),
            Some(next) => {
                let edge = world.edge(next);
                let met = edge
                    .curve()
                    .intersect_surface(
                        &Surface::Plane(plane),
                        edge.t0(),
                        edge.t1(),
                        Box2::unbounded(),
                        edge.tolerance(),
                    )
                    .ok()?;
                let nearest = met.points.iter().min_by(|a, b| {
                    let way = |t: f64| edge.curve().eval(t).dist(vertex.point());
                    compare_exact(
                        way(a.t),
                        way(b.t),
                        "distances of places on one edge from its end, the nearest first",
                    )
                })?;
                let point = edge.curve().eval(nearest.t);
                let is_inside = edge.vertices().all(|v| {
                    let tol = larger_tolerance(v.tolerance(), edge.tolerance());
                    compare_with_tolerance(point.dist(v.point()), MIN_FEATURE_FACTOR * tol, tol) == Comparison::Greater
                });
                if !is_inside {
                    return None;
                }
                CornerOn::Edge(next, nearest.t)
            }
        };
        Some(FlatEnd {
            edge: self.edge,
            vertex: self.vertex,
            on,
            faces: self.faces,
            along: self.along,
            plane,
        })
    }
}

/// Where the straight way in the parameter plane of `face` from `from`, on its boundary at the corner, to the touch of
/// the ball at `to` leaves the face, or the smooth edge of it on which the touch lies; none where the touch lies inside.
/// The edges `beside`, those of the blends at the corner and the one the ball came over, are not left.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the crossings of the way fail.
fn way_off(
    world: &World,
    (face, beside): (FaceId, &[EdgeId]),
    from: Vec2,
    (to, point): (Vec2, Vec3),
    radius: f64,
) -> Result<Option<Crossing>, BlendError> {
    let on = world.face(face);
    let onto = |edge: EdgeRef<'_>, s: f64, touched: bool| {
        let beyond = edge.faces().map(|f| f.id()).find(|&f| f != face)?;
        let place = edge.lane_in(beyond)?.pcurve().eval(s);
        Some(Crossing {
            edge: edge.id(),
            beyond,
            place,
            touched,
        })
    };
    let touched = on
        .lanes()
        .map(|lane| lane.edge())
        .filter(|edge| edge.is_smooth() && !beside.contains(&edge.id()))
        .find_map(|edge| {
            // The touch of a solved ball is exact to the linear resolution.
            let s = on_edge_within(edge, point, (LINEAR_RESOLUTION, radius))?;
            onto(edge, s, true)
        });
    if touched.is_some() || on_support(world, (face, to)) {
        return Ok(touched);
    }
    let (Some(&first), Some(&last)) = (beside.first(), beside.last()) else {
        return Ok(None);
    };
    let to = on.surface().unrolled(to, from);
    // A straight line in the parameter plane is exact on its surface: its tolerance is the linear resolution.
    let Some((edge, along)) = line_crossing(world, face, (from, to), LINEAR_RESOLUTION, (first, last))? else {
        return Ok(None);
    };
    let place = from + (to - from) * along;
    let edge = world.edge(edge);
    let (s, _) = edge
        .curve()
        .project(on.surface().eval(place.x, place.y), edge.t0(), edge.t1());
    Ok(onto(edge, s, false))
}

#[cfg(test)]
#[path = "advance_tests.rs"]
mod tests;
