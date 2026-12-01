//! Undo/redo by document snapshots. Heavy data is shared through `Arc`, so a snapshot costs
//! the object lists, not the geometry; the snapshots themselves are shared too, so a copy of the
//! history (a session fork) costs one pointer per step.
use crate::Document;
use std::sync::Arc;

/// Default maximum number of undo steps kept.
pub const DEFAULT_DEPTH: usize = 100;

/// Undo and redo stacks.
#[derive(Clone, Debug)]
pub struct History {
    undo: Vec<(String, Arc<Document>)>,
    redo: Vec<(String, Arc<Document>)>,
    depth: usize,
    /// Steps ever recorded: grows with every `push`, also when the oldest step is dropped at the
    /// depth limit (the length then stays the same), so a caller can tell a new step from none.
    pushes: u64,
    /// Times the history was cleared (a new or opened document): another document, whatever ids it reuses.
    epoch: u64,
}

impl Default for History {
    fn default() -> Self {
        Self { undo: Vec::new(), redo: Vec::new(), depth: DEFAULT_DEPTH, pushes: 0, epoch: 0 }
    }
}

impl History {
    /// Records the state before a change labelled `label`; clears redo.
    pub fn push(&mut self, label: &str, before: Document) {
        self.pushes += 1;
        self.undo.push((label.to_string(), Arc::new(before)));
        if self.undo.len() > self.depth {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    /// Steps back: returns the state to restore, given the current one.
    pub fn undo(&mut self, current: Document) -> Option<(String, Document)> {
        let (label, prev) = self.undo.pop()?;
        self.redo.push((label.clone(), Arc::new(current)));
        Some((label, Arc::unwrap_or_clone(prev)))
    }

    /// Steps forward.
    pub fn redo(&mut self, current: Document) -> Option<(String, Document)> {
        let (label, next) = self.redo.pop()?;
        self.undo.push((label.clone(), Arc::new(current)));
        Some((label, Arc::unwrap_or_clone(next)))
    }

    /// Steps ever recorded (see the field).
    #[must_use]
    pub fn pushes(&self) -> u64 {
        self.pushes
    }

    /// Steps that can be undone now (the length of [`History::undo_labels`], without building it).
    #[must_use]
    pub fn undo_len(&self) -> usize {
        self.undo.len()
    }

    /// The most undo steps kept: at this length a new step drops the oldest.
    #[must_use]
    pub fn depth(&self) -> usize {
        self.depth
    }

    /// Times the history was cleared: it changes when the document is replaced.
    #[must_use]
    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    /// Labels that can be undone, most recent last.
    #[must_use]
    pub fn undo_labels(&self) -> Vec<&str> {
        self.undo.iter().map(|(l, _)| l.as_str()).collect()
    }

    /// Number of redo steps.
    #[must_use]
    pub fn redo_len(&self) -> usize {
        self.redo.len()
    }

    /// Forgets everything (new or opened document).
    pub fn clear(&mut self) {
        self.epoch += 1;
        self.undo.clear();
        self.redo.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use surfacecraft_geom::Mesh;

    #[test]
    fn the_push_count_grows_at_the_depth_limit_and_the_epoch_with_a_clear() {
        let mut h = History { depth: 2, ..History::default() };
        for k in 0..4 {
            h.push(&format!("step {k}"), Document::new());
        }
        assert_eq!((h.undo_labels().len(), h.pushes()), (2, 4), "the length stays, the count does not");
        assert_eq!(h.undo_labels(), ["step 2", "step 3"]);
        let epoch = h.epoch();
        h.clear();
        assert_eq!((h.epoch(), h.pushes()), (epoch + 1, 4), "a clear starts another epoch, the count goes on");
    }

    #[test]
    fn undo_redo_cycle() {
        let mut h = History::default();
        let mut d = Document::new();
        h.push("add", d.clone());
        d.add_mesh("a", Mesh::default());
        let (_, prev) = h.undo(d.clone()).unwrap();
        assert!(prev.meshes.is_empty());
        let (_, next) = h.redo(prev).unwrap();
        assert_eq!(next.meshes.len(), 1);
        assert!(h.redo(next).is_none());
    }
}
