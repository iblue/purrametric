//! The translation of the old features that copy: `mirror` as a Mirror, `lpattern` and `cpattern` as a Linear and a
//! Circular Pattern.
//!
//! An old mirror or pattern copies one kind of seed, and the feature of the kernel copies the same:
//!
//! | The old feature copies | How the old copies stood | Here |
//! |---|---|---|
//! | features (`seeds`) | their tools applied to the solid with the operation of each, an added copy that touches nothing a lump of its own; their blends made again | [`Seed::Geometry`] of the features of the kernel they became; an added copy that touches no body of its scope fails the feature |
//! | sheets (`seeds` that are keys of sheets) | a sheet of the feature's own; the images of a mirror with `merge` knit to the seeds where they meet, a solid where that closes them; a seed of a mirror that lies on its own image trimmed again with the image of the tool of its trim; a seed of a pattern that a trim at a sheet made trimmed again with the tool of its trim moved by each instance, an instance whose tool cuts it nowhere cutting nothing, and copied as any other sheet where no moved tool cuts it | [`Seed::Bodies`] of the sheets as new bodies, the sheet of the feature; Knits of the sheets that meet after a mirror with `merge` ([`Builder::knit_closing`]); seeds on their images as [`Builder::mirror_on_image`]; the seed of a pattern made by a trim at a sheet as [`Builder::pattern_of_trim`] |
//! | bodies (`bodies`) | each copy a lump of its own, also where it touches another; the copies of sheets the sheet of the feature | [`Seed::Bodies`] as new bodies, the copies of sheets the sheet of the feature |
//! | the solid (a mirror with `body`, which reads neither `seeds` nor `bodies`) | the image of every lump; with `merge` united with the solid where their boxes overlap, else a lump of its own, also where it touches | [`Seed::Bodies`] of every solid as new bodies |
//!
//! A copy that is a new solid joins the solids it touches by a Boolean after the feature, as the old solid took every
//! solid it gained ([`Builder::join_solids`]): the copies of the tools of a feature that made a solid of its own, and
//! the images of the solid with `merge`. The copies of bodies and the images of the solid without `merge` stay apart,
//! as the old ones did. So the unions that joined the solid of a seed feature are no seeds: its copies are joined
//! anew. Seeds of more than one kind are unsupported.
//!
//! The fields as the old regeneration read them:
//!
//! | Old field | Here |
//! |---|---|
//! | `dir` (linear), `axis` (circular) | the direction or the axis ([`Builder::axis`]) |
//! | `count` | the count of the first direction, following its expression |
//! | `spacing` (linear), `angle` (circular, in degrees, a full turn where it is missing) | the spacing; a negative one measures the other way: its size, the direction flipped |
//! | `reverse` | the direction flipped |
//! | `equal` (circular) | where it is not `false`, the angle the instances share: a full turn among all of them, a smaller angle from the first to the last ([`AngularSpacing::Equal`]; an angle above a full turn fails); else the angle from one to the next |
//! | `dir2`, `count2`, `spacing2`, `reverse2` (linear) | a second direction read as the first; none where `dir2` is missing |
//! | `skip` | the instances skipped, by the keys `i:j` the old pattern matched as text against the indices of its instances, counted from 1 along each direction; a key that matched none (the seed's, which the old pattern never placed, and one written otherwise) is left out |
//! | `plane` (mirror) | the plane |
//! | `body`, `merge` (mirror) | the first table; `merge`, which the old mirror read for sheets and the solid only, is on where it is not `false` |
//! | `imagesNamed` (mirror) | which seeds that lie on their images the old mirror copied instead of trimming them again; the block `located` lists the others (`onImage`), which are trimmed again ([`Builder::mirror_on_image`]) |
//!
//! `num`, `seq` and `visible` belong to the old application; its regeneration did not read them.

use pm_expression::{Expression, NumberKind};
use pm_features::{
    AngularSpacing, CircularDirection, Feature, FeatureParameter, LinearDirection, MirrorFeature, OfTwo,
    PatternFeature, PatternLayout, SEED, Seed, ToolOperation,
};
use pm_naming::{Name, Reference, Token};
use pm_topology::BodyKind;
use serde_json::Value;

use super::document::OldFeature;
use super::solids::{FULL_TURN_DEGREES, side};
use super::{Builder, Step, unsupported};
use crate::TranslationError;

/// What an old mirror or pattern copies (the first table of the module).
#[derive(Clone, Debug)]
enum Copied {
    /// Features: the features of the kernel they became, but the unions that joined their solids.
    Features(Vec<Name>),
    /// Sheets by their keys: the keys and the references to the sheets of the kernel they became.
    Sheets(Vec<String>, Vec<Reference>),
    /// Bodies: the references to them.
    Bodies(Vec<Reference>),
    /// The solid: the references to every solid, and whether their images join the solids they touch (`merge`).
    Solid(Vec<Reference>, bool),
}

impl Copied {
    /// The seed of the kernel that copies the same: the features by Geometry pattern, everything else as new bodies.
    fn seed(&self) -> Seed {
        match self {
            Copied::Features(names) => Seed::Geometry(names.clone()),
            Copied::Sheets(_, bodies) | Copied::Bodies(bodies) | Copied::Solid(bodies, _) => Seed::Bodies {
                bodies: bodies.clone(),
                operation: ToolOperation::NewBody,
            },
        }
    }
}

/// Whether the old mirror `f` merges (`merge`): where it is not `false`.
fn merges(f: &OldFeature<'_>) -> bool {
    f.get("merge").and_then(Value::as_bool) != Some(false)
}

/// The instances the old pattern `f` skips (`skip`), by their indices: the keys `i:j` the old pattern matched as text
/// against the indices of its instances, counted from 1 along each direction. A key that matched no instance is left
/// out: the seed's, which the old pattern never placed, and one not written as the old pattern wrote indices (a sign,
/// a leading zero, a space).
fn skipped(f: &OldFeature<'_>) -> Vec<(u32, u32)> {
    f.strings("skip")
        .into_iter()
        .filter_map(|key| {
            let (i, j) = key.split_once(':')?;
            let index = (i.parse::<u32>().ok()?, j.parse::<u32>().ok()?);
            let written = format!("{}:{}", index.0, index.1) == key;
            let counted = index.0 >= SEED.0 && index.1 >= SEED.1;
            (written && counted && index != SEED).then_some(index)
        })
        .collect()
}

impl Builder {
    /// An old `mirror` as a Mirror of what it copies in its plane, its copies left as the old ones stood (module
    /// doc).
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a mirror without a plane; those of [`Builder::plane_choice`] and of
    /// [`Builder::copied`]; those of [`Builder::mirror_on_image`] for sheets that lie on their own images, which the
    /// old mirror trimmed again with the mirrored tool of the trim that made them.
    pub(super) fn mirror(&mut self, f: &OldFeature<'_>) -> Step {
        let plane = f
            .get("plane")
            .ok_or_else(|| TranslationError::Malformed("the plane of a mirror".into()))?;
        let (plane, _) = self.plane_choice(f, plane)?;
        let copied = if f.flag("body") {
            // The old mirror of the solid read neither its seeds nor its bodies.
            f.unused(&["seeds", "bodies"]);
            Copied::Solid(self.solids()?, merges(f))
        } else {
            self.copied(f)?
        };
        if matches!(copied, Copied::Features(_) | Copied::Bodies(_)) {
            // The old mirror merged the images of sheets and of the solid only.
            f.unused(&["merge"]);
        }
        // The seeds named here the old mirror copied instead of trimming them again where they lay on their images;
        // the block `located` lists the seeds it trimmed again (`onImage`), so the field changes nothing more.
        f.unused(&["imagesNamed"]);
        if let Copied::Sheets(keys, _) = &copied {
            let on_image: Vec<String> = f
                .located()
                .and_then(|l| l.get("onImage"))
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .filter(|k| keys.iter().any(|s| s == k))
                .map(str::to_string)
                .collect();
            if !on_image.is_empty() {
                return self.mirror_on_image(f, plane, keys, &on_image);
            }
        }
        let name = self.part.new_feature_name(Token::Mirror);
        let mirror = Feature::Mirror(MirrorFeature::new(name, plane, copied.seed(), false));
        self.copies(f, mirror, copied)
    }

    /// An old circular pattern `cpattern` about an axis as a Circular Pattern of what it copies (module doc).
    ///
    /// # Errors
    /// Those of [`Builder::axis`], of the count and the angle ([`OldFeature::driven_number`],
    /// [`OldFeature::number`]) and of [`Builder::copied`].
    pub(super) fn circular_pattern(&mut self, f: &OldFeature<'_>) -> Step {
        let axis = self.axis(f.object("axis").as_ref())?;
        let count = f.driven_number("count", 1.0, NumberKind::Count, self.part.variable_values())?;
        let (angle, against) = side(f.number("angle", FULL_TURN_DEGREES)?.to_radians());
        let spacing = if f.get("equal").and_then(Value::as_bool) == Some(false) {
            AngularSpacing::Instance(angle)
        } else {
            AngularSpacing::Equal(angle)
        };
        let layout = PatternLayout::Circular {
            axis,
            flip: f.flag("reverse") != against,
            first: CircularDirection {
                spacing,
                count: count.count(),
                increment: 0.0,
            },
            second: None,
        };
        let drivers = count
            .driver(FeatureParameter::Count(OfTwo::First))
            .into_iter()
            .collect();
        self.pattern(f, layout, Token::CircularPattern, drivers)
    }

    /// An old linear pattern `lpattern` along a direction, and along a second one where it has `dir2`, as a Linear
    /// Pattern of what it copies (module doc).
    ///
    /// # Errors
    /// Those of [`Builder::linear_direction`], of the counts ([`OldFeature::driven_number`]) and of
    /// [`Builder::copied`].
    pub(super) fn linear_pattern(&mut self, f: &OldFeature<'_>) -> Step {
        let values = self.part.variable_values();
        let count = f.driven_number("count", 1.0, NumberKind::Count, values)?;
        let first = self.linear_direction(f, ["dir", "spacing", "reverse"], count.count())?;
        let mut drivers: Vec<(FeatureParameter, Expression)> = count
            .driver(FeatureParameter::Count(OfTwo::First))
            .into_iter()
            .collect();
        let second = match f.get("dir2") {
            None => {
                // The count, spacing and side of a second direction the old pattern read only with that direction.
                f.unused(&["count2", "spacing2", "reverse2"]);
                None
            }
            Some(_) => {
                let count = f.driven_number("count2", 1.0, NumberKind::Count, values)?;
                drivers.extend(count.driver(FeatureParameter::Count(OfTwo::Second)));
                Some(self.linear_direction(f, ["dir2", "spacing2", "reverse2"], count.count())?)
            }
        };
        let layout = PatternLayout::Linear {
            first,
            second,
            seed_only: false,
        };
        self.pattern(f, layout, Token::LinearPattern, drivers)
    }

    /// The direction of the old linear pattern `f` that its fields `[direction, spacing, reverse]` give, with `count`
    /// instances along it: the axis of the direction, flipped where `reverse` is set or the spacing is negative,
    /// spaced by the size of the spacing.
    ///
    /// # Errors
    /// Those of [`Builder::axis`]; [`TranslationError::Unsupported`] for an expression as the spacing.
    fn linear_direction(
        &self,
        f: &OldFeature<'_>,
        [direction, spacing, reverse]: [&str; 3],
        count: u32,
    ) -> Result<LinearDirection, TranslationError> {
        let direction = self.axis(f.object(direction).as_ref())?;
        let (spacing, against) = side(f.number(spacing, 0.0)?);
        Ok(LinearDirection {
            direction,
            flip: f.flag(reverse) != against,
            spacing,
            count,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        })
    }

    /// Inserts the pattern of `layout` of what the old pattern `f` copies, without the instances it skips, its counts
    /// following the expressions of `drivers`, and leaves its copies as the old ones stood ([`Builder::copies`]); of a
    /// sheet a trim at a sheet made, the trim done again ([`Builder::pattern_of_trim`]).
    ///
    /// # Errors
    /// Those of [`Builder::copied`], of [`Builder::copies`] and of [`Builder::pattern_of_trim`];
    /// [`TranslationError::Unsupported`] for several sheets of which a trim at a sheet made one.
    fn pattern(
        &mut self,
        f: &OldFeature<'_>,
        layout: PatternLayout,
        token: Token,
        drivers: Vec<(FeatureParameter, Expression)>,
    ) -> Step {
        let copied = self.copied(f)?;
        let name = self.part.new_feature_name(token);
        let make = |seed: Seed| {
            let mut pattern = Feature::Pattern(PatternFeature::new(
                name.clone(),
                layout.clone(),
                seed,
                skipped(f),
                false,
            ));
            pattern.set_drivers(drivers.clone());
            pattern
        };
        if let Copied::Sheets(keys, _) = &copied
            && keys.iter().any(|k| self.trimmed_at_sheet(k))
        {
            let [key] = keys.as_slice() else {
                return Err(unsupported(
                    "a pattern of several sheets of which a trim at a sheet made one",
                ));
            };
            let key = key.clone();
            return self.pattern_of_trim(f, &make, &key, copied);
        }
        self.copies(f, make(copied.seed()), copied)
    }

    /// The old pattern `f` of the one sheet `key` that a trim at a sheet made, as the pattern `make` of a seed: the old
    /// pattern trimmed the sheet again with the tool of that trim moved by each instance, an instance whose moved tool
    /// cuts the sheet nowhere cutting nothing, and copied the sheet as any other only where no moved tool cut it. So it
    /// is the pattern of the features of the trim, those that built its tool and the trim ([`Builder::trim_again`]):
    /// the tool regenerated where each instance moves it, the trim done again with it on the same sheet, an instance
    /// in which it cuts nothing not made. The copies of the tool, which the old pattern never made bodies, are deleted
    /// after it ([`Builder::delete_tool_copies`]); where it made none, no instance cut, and the pattern copies the sheet
    /// instead ([`Builder::copies`]). The trimmed sheet is the sheet of the old pattern, made by the trim of its seed
    /// for a later copy of it, as the old pattern left it.
    ///
    /// # Errors
    /// Those of [`Builder::trim_again`], of [`Builder::delete_tool_copies`] and of [`Builder::copies`]; the failure of
    /// the pattern.
    fn pattern_of_trim(
        &mut self,
        f: &OldFeature<'_>,
        make: &dyn Fn(Seed) -> Feature,
        key: &str,
        copied: Copied,
    ) -> Step {
        let (features, tools) = self.trim_again(key)?;
        let sheets: Vec<Name> = self.surfaces[key].clone();
        let before = self.body_names();
        let pattern = make(Seed::Features(features));
        let name = pattern.name().clone();
        let at = self.part.insert(pattern);
        if let Err(failure) = self.part.regenerate(at) {
            return Ok(Err(failure));
        }
        match self.delete_tool_copies(&name, &tools)? {
            Err(failure) => Ok(Err(failure)),
            Ok(true) => {
                self.surfaces.remove(key);
                let made = self.left(&before, &sheets);
                self.surfaces.insert(f.id().to_string(), made);
                self.trimmed_like(f.id(), key);
                Ok(Ok(()))
            }
            Ok(false) => {
                self.part.replace(at, make(copied.seed()));
                self.copies_at(f, at, &before, copied)
            }
        }
    }

    /// What the old mirror or pattern `f` copies besides the solid: the features, the sheets or the bodies it names.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a feature or a sheet that is not there and for a seed that names nothing;
    /// [`TranslationError::Unsupported`] for seeds of more than one kind; those of [`Builder::old_bodies`].
    fn copied(&self, f: &OldFeature<'_>) -> Result<Copied, TranslationError> {
        let seeds = f.strings("seeds");
        let bodies = f
            .get("bodies")
            .and_then(Value::as_array)
            .is_some_and(|list| !list.is_empty());
        let (sheets, features): (Vec<&str>, Vec<&str>) = seeds.iter().partition(|s| self.surfaces.contains_key(**s));
        match (bodies, sheets.is_empty(), features.is_empty()) {
            (true, true, true) => Ok(Copied::Bodies(self.old_bodies(f)?)),
            (false, false, true) => {
                let mut bodies = Vec::new();
                for key in &sheets {
                    bodies.extend(self.surface(key)?);
                }
                Ok(Copied::Sheets(sheets.iter().map(|s| s.to_string()).collect(), bodies))
            }
            (false, true, false) => Ok(Copied::Features(self.copied_features(&features)?)),
            (false, true, true) => Err(TranslationError::Unresolved("a mirror or pattern of nothing".into())),
            (true, _, _) | (false, false, false) => {
                Err(unsupported("a mirror or pattern of more than one kind of seed"))
            }
        }
    }

    /// The features of the kernel the old features `ids` became, but the unions that joined the solids they made to
    /// the solids they touched (the Booleans of a translation are those unions, [`Builder::join_solids`]): a mirror
    /// or a pattern copies the tools and joins its copies anew.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for an old feature that no feature before translated.
    fn copied_features(&self, ids: &[&str]) -> Result<Vec<Name>, TranslationError> {
        let joins = |name: &Name| {
            self.part
                .position(name)
                .is_some_and(|at| matches!(self.part.features()[at], Feature::Boolean(_)))
        };
        let mut names = Vec::new();
        for id in ids {
            let made = self
                .features
                .get(*id)
                .ok_or_else(|| TranslationError::Unresolved(format!("no feature {id}")))?;
            names.extend(made.iter().filter(|name| !joins(name)).cloned());
        }
        Ok(names)
    }

    /// Inserts and regenerates `feature`, the mirror or pattern of the old feature `f` that copies `copied`, and
    /// leaves its copies as the old ones stood ([`Builder::copies_at`]).
    ///
    /// # Errors
    /// Those of [`Builder::copies_at`].
    fn copies(&mut self, f: &OldFeature<'_>, feature: Feature, copied: Copied) -> Step {
        let before = self.body_names();
        let at = self.part.insert(feature);
        self.copies_at(f, at, &before, copied)
    }

    /// Regenerates the mirror or pattern at `at` of the old feature `f` that copies `copied`, the bodies before it
    /// `before`, and leaves its copies as the old ones stood (module doc): the new solids of copies of features and of
    /// images of the solid with `merge` joined to the solids they touch; the new sheets the sheet of the old feature,
    /// the images of sheets by a mirror with `merge` knit to their seeds instead, a solid where that closes them.
    ///
    /// # Preconditions
    /// The feature at `at` is the last of the part, a Mirror or a Pattern.
    ///
    /// # Errors
    /// The failure of the feature, of a union after it or of the Knit.
    fn copies_at(&mut self, f: &OldFeature<'_>, at: usize, before: &[Name], copied: Copied) -> Step {
        let mirror = matches!(self.part.features()[at], Feature::Mirror(_));
        if let Err(failure) = self.part.regenerate(at) {
            return Ok(Err(failure));
        }
        let made = self.left(before, &[]);
        match copied {
            Copied::Features(_) | Copied::Solid(_, true) => Ok(self.join_solids(&made)),
            Copied::Solid(_, false) => Ok(Ok(())),
            Copied::Sheets(keys, seeds) if mirror && merges(f) => {
                let mut sheets: Vec<Name> = seeds.iter().map(|r| r.name().clone()).collect();
                sheets.extend(made);
                for key in &keys {
                    self.surfaces.remove(key);
                }
                self.knit_closing(f.id(), sheets)
            }
            Copied::Sheets(..) | Copied::Bodies(_) => {
                let sheets: Vec<Name> = made
                    .into_iter()
                    .filter(|n| {
                        self.body_named(n)
                            .is_some_and(|b| self.state().world().body(b).kind() == BodyKind::Sheet)
                    })
                    .collect();
                if !sheets.is_empty() {
                    self.surfaces.insert(f.id().to_string(), sheets);
                }
                Ok(Ok(()))
            }
        }
    }
}

#[cfg(test)]
mod tests;
