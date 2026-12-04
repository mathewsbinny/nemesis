//! Strongly-typed, deterministic identifiers and generational handles.

use core::fmt;

/// Discrete simulation step counter.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
pub struct Tick(pub u64);

impl Tick {
    /// Returns the next simulation tick.
    #[inline]
    pub const fn next(self) -> Self {
        Self(self.0 + 1)
    }
}

/// Root deterministic seed for a simulation world.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
pub struct WorldSeed(pub u64);

/// Faction or team identifier (symmetric: no hardcoded "player" vs "enemy").
///
/// `FactionId(0)` ([`FactionId::NONE`]) is no side: an entity of no faction (an empty vehicle, a spectator, a
/// prop) is nobody's enemy and never a contact.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
pub struct FactionId(pub u16);

impl FactionId {
    /// No side (see the type).
    pub const NONE: Self = Self(0);

    /// Whether this is a side (not [`FactionId::NONE`]).
    #[inline]
    pub const fn is_side(self) -> bool {
        self.0 != 0
    }

    /// Whether an entity of faction `other` is hostile to this side: both are sides and they differ. An entity
    /// without a faction is no side.
    #[inline]
    pub fn hostile_to(self, other: Option<Self>) -> bool {
        self.is_side() && other.is_some_and(|o| o.is_side() && o != self)
    }
}

/// Spatial objective or region identifier.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
pub struct ZoneId(pub u32);

/// Unique identifier for a static or dynamic obstacle in the spatial proxy.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
pub struct ObstacleId(pub u32);

/// Unique identifier for a command order issued across the command graph.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
pub struct OrderId(pub u64);

macro_rules! define_generational_id {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash)]
        pub struct $name {
            index: u32,
            generation: u32,
        }

        impl $name {
            /// Creates a new generational handle from an index and generation.
            #[inline]
            pub const fn new(index: u32, generation: u32) -> Self {
                Self { index, generation }
            }

            /// Returns the slot index.
            #[inline]
            pub const fn index(self) -> u32 {
                self.index
            }

            /// Returns the generation counter for ABA safety.
            #[inline]
            pub const fn generation(self) -> u32 {
                self.generation
            }

            /// Packs the handle into a deterministic `u64` (`generation << 32 | index`).
            #[inline]
            pub const fn to_raw(self) -> u64 {
                ((self.generation as u64) << 32) | (self.index as u64)
            }

            /// Unpacks a handle from its raw `u64` representation.
            #[inline]
            pub const fn from_raw(raw: u64) -> Self {
                Self {
                    index: raw as u32,
                    generation: (raw >> 32) as u32,
                }
            }
        }

        impl fmt::Debug for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(f, "{}({}v{})", stringify!($name), self.index, self.generation)
            }
        }
    };
}

define_generational_id!(
    /// Generational handle identifying a world entity (infantry, vehicle, objective, etc.).
    EntityId
);

define_generational_id!(
    /// Generational handle identifying an autonomous agent managed by Nemesis.
    AgentId
);

define_generational_id!(
    /// Generational handle identifying a node in the recursive holonic command graph.
    CommandNodeId
);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generational_id_roundtrip() {
        let id = EntityId::new(42, 7);
        let raw = id.to_raw();
        let unpacked = EntityId::from_raw(raw);
        assert_eq!(id, unpacked);
        assert_eq!(unpacked.index(), 42);
        assert_eq!(unpacked.generation(), 7);
    }

    #[test]
    fn faction_none_is_nobodys_enemy() {
        let (a, b) = (FactionId(1), FactionId(2));
        assert!(a.hostile_to(Some(b)) && b.hostile_to(Some(a)));
        assert!(!a.hostile_to(Some(a)));
        assert!(!a.hostile_to(Some(FactionId::NONE)) && !a.hostile_to(None));
        assert!(!FactionId::NONE.hostile_to(Some(a)));
    }
}
