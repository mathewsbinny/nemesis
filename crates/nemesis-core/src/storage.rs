//! Minimal generational sparse-set component storage for combined-arms entity composition.

use nemesis_proto::EntityId;

#[derive(Copy, Clone, Debug)]
struct SparseEntry {
    dense_index: u32,
    generation: u32,
}

/// Typed sparse-set table mapping `EntityId` -> `T` with O(1) lookup, insert, and swap-remove.
///
/// Only entities that possess capability `T` consume dense storage.
#[derive(Clone, Debug)]
pub struct ComponentTable<T> {
    sparse: Vec<Option<SparseEntry>>,
    dense_ids: Vec<EntityId>,
    dense_values: Vec<T>,
}

impl<T> Default for ComponentTable<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> ComponentTable<T> {
    pub fn new() -> Self {
        Self {
            sparse: Vec::new(),
            dense_ids: Vec::new(),
            dense_values: Vec::new(),
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.dense_values.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.dense_values.is_empty()
    }

    /// Inserts or replaces the component for `entity`.
    pub fn insert(&mut self, entity: EntityId, value: T) -> Option<T> {
        let idx = entity.index() as usize;
        if idx >= self.sparse.len() {
            self.sparse.resize(idx + 1, None);
        }

        if let Some(entry) = self.sparse[idx] {
            if entry.generation == entity.generation() {
                let dense_i = entry.dense_index as usize;
                return Some(core::mem::replace(&mut self.dense_values[dense_i], value));
            }
            // Stale generation in slot: replace the old dense entry cleanly.
            let old_dense = entry.dense_index as usize;
            self.dense_ids[old_dense] = entity;
            self.sparse[idx] = Some(SparseEntry {
                dense_index: entry.dense_index,
                generation: entity.generation(),
            });
            self.dense_values[old_dense] = value;
            return None;
        }

        let dense_index = self.dense_values.len() as u32;
        self.dense_ids.push(entity);
        self.dense_values.push(value);
        self.sparse[idx] = Some(SparseEntry {
            dense_index,
            generation: entity.generation(),
        });
        None
    }

    /// Returns a shared reference if `entity` (matching generation) has this component.
    #[inline]
    pub fn get(&self, entity: EntityId) -> Option<&T> {
        let entry = self
            .sparse
            .get(entity.index() as usize)
            .copied()
            .flatten()?;
        if entry.generation == entity.generation() {
            self.dense_values.get(entry.dense_index as usize)
        } else {
            None
        }
    }

    /// Returns a mutable reference if `entity` (matching generation) has this component.
    #[inline]
    pub fn get_mut(&mut self, entity: EntityId) -> Option<&mut T> {
        let entry = self
            .sparse
            .get(entity.index() as usize)
            .copied()
            .flatten()?;
        if entry.generation == entity.generation() {
            self.dense_values.get_mut(entry.dense_index as usize)
        } else {
            None
        }
    }

    /// Removes the component for `entity` in O(1) via swap-remove.
    pub fn remove(&mut self, entity: EntityId) -> Option<T> {
        let idx = entity.index() as usize;
        let entry = self.sparse.get(idx).copied().flatten()?;
        if entry.generation != entity.generation() {
            return None;
        }

        self.sparse[idx] = None;
        let dense_i = entry.dense_index as usize;
        let last_i = self.dense_values.len() - 1;

        self.dense_ids.swap_remove(dense_i);
        let removed = self.dense_values.swap_remove(dense_i);

        if dense_i != last_i {
            let moved_id = self.dense_ids[dense_i];
            self.sparse[moved_id.index() as usize] = Some(SparseEntry {
                dense_index: dense_i as u32,
                generation: moved_id.generation(),
            });
        }

        Some(removed)
    }

    /// Iterates densely over `(EntityId, &T)` pairs.
    #[inline]
    pub fn iter(&self) -> impl Iterator<Item = (EntityId, &T)> {
        self.dense_ids.iter().copied().zip(self.dense_values.iter())
    }

    /// Returns all `(EntityId, &T)` pairs sorted deterministically by `EntityId`.
    pub fn sorted_entries(&self) -> Vec<(EntityId, &T)> {
        let mut entries: Vec<(EntityId, &T)> = self.iter().collect();
        entries.sort_unstable_by_key(|(id, _)| *id);
        entries
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sparse_set_respects_generations_and_swap_remove() {
        let mut table = ComponentTable::<i32>::new();
        let e1 = EntityId::new(1, 0);
        let e2 = EntityId::new(2, 0);
        let e1_stale = EntityId::new(1, 1);

        table.insert(e1, 10);
        table.insert(e2, 20);
        assert_eq!(table.get(e1), Some(&10));
        assert_eq!(table.get(e1_stale), None);

        assert_eq!(table.remove(e1), Some(10));
        assert_eq!(table.get(e1), None);
        assert_eq!(table.get(e2), Some(&20));
        assert_eq!(table.len(), 1);
    }
}
