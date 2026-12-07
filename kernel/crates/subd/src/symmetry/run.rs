//! Running an operation on a cage with symmetric components: on the domain alone where that is enough, else on the
//! expanded cage, and the fold of the result.

use crate::apply::{Applied, CageOp};
use crate::cage::{Cage, Element, Elements};
use crate::error::CageError;
use crate::ops::Outcome;
use crate::ops::support::surviving;
use crate::source::GeometrySource;
use crate::symmetry::Expansion;
use crate::symmetry::expand::Pairing;
use crate::symmetry::fold::fold;
use crate::symmetry::transport::Transport;

impl Cage {
    /// Applies an operation to a cage that has symmetric components; see [`Cage::apply_images`].
    ///
    /// # Preconditions
    /// The cage has a symmetry and the operation is not a tool of the symmetry itself.
    pub(crate) fn apply_symmetric(
        &self,
        op: &CageOp,
        images: &[u32],
        context: &dyn GeometrySource,
    ) -> Result<Applied, CageError> {
        let view = self.symmetric_view()?;
        let named = op.elements();
        if !named.iter().any(|&element| view.symmetry_of(element).is_some()) {
            if let Some((element, _)) = named.into_iter().zip(images).find(|&(_, &image)| image != 0) {
                return Err(CageError::NoSuchImage(element));
            }
            return self.apply_plain(op, context);
        }
        if op.only_moves() {
            let mut transport = Transport::carrier(&view, named.first().copied(), images)?;
            let carried = op.carried(&mut transport)?;
            if !transport.is_beyond_domain() {
                return self.apply_on_domain(op, &carried, &view, context);
            }
        }
        let expansion = self.expansion()?;
        self.apply_on_expansion(op, images, &expansion, context)
    }

    /// Runs the operation, carried to the domain, on the domain alone and folds the result.
    pub(crate) fn apply_on_domain(
        &self,
        op: &CageOp,
        carried: &CageOp,
        view: &Expansion,
        context: &dyn GeometrySource,
    ) -> Result<Applied, CageError> {
        let Outcome {
            cage,
            created,
            selection,
        } = self.run_operation(carried, context)?;
        let cage = self.restore_frozen(cage)?;
        let folded = fold(
            cage.with_symmetries(Vec::new()),
            view.face_labels(),
            &self.symmetries,
            &self.numbers.counters,
            Pairing::Fold,
        )?;
        self.conclude(op, folded, created, selection, &|element| element)
    }

    /// Runs the operation, carried into the frame of its first element, on the expanded cage and folds the result.
    pub(crate) fn apply_on_expansion(
        &self,
        op: &CageOp,
        images: &[u32],
        expansion: &Expansion,
        context: &dyn GeometrySource,
    ) -> Result<Applied, CageError> {
        let source = |element: Element| expansion.source_element(element);
        let named = op.elements();
        let mut transport = Transport::carrier(expansion, named.first().copied(), images)?;
        let carried = op.carried(&mut transport)?;
        let expanded = expansion.cage();
        let Outcome {
            cage,
            created,
            selection,
        } = expanded
            .run_operation(&carried, context)
            .map_err(|error| error.with_sources(&source))?;
        let cage = expanded
            .restore_frozen(cage)
            .map_err(|error| error.with_sources(&source))?;
        let folded = fold(
            cage,
            expansion.face_labels(),
            &self.symmetries,
            &self.numbers.counters,
            Pairing::Fold,
        )
        .map_err(|error| error.with_sources(&source))?;
        self.conclude(op, folded, created, selection, &source)
    }

    /// The result of an operation on a symmetric cage once it is folded: frozen vertices back, the symmetry checked, the
    /// elements that are gone dropped from what was created and selected.
    fn conclude(
        &self,
        op: &CageOp,
        folded: Cage,
        created: Elements,
        selection: Elements,
        source: &dyn Fn(Element) -> Element,
    ) -> Result<Applied, CageError> {
        let folded = self.restore_frozen(folded)?;
        // What the user can cause: a domain that cannot be expanded. The other invariants are the operation's to keep.
        folded.check_symmetries().map_err(|error| error.with_sources(source))?;
        let created = surviving(&folded, created);
        let selection = surviving(&folded, selection);
        self.finish(op, folded, created, selection)
    }
}
