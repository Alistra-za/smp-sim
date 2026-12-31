//! Skyrim SMP hair and cloth without the game. `system` runs, `trace` reads the plugin's recordings, `check` compares
//! one step at a time, `replay` runs on by itself, `animation` moves the actor, `skin` finds skin that comes through
//! cloth, `picture` draws.
pub mod against;
pub mod animation;
pub mod build;
pub mod check;
pub mod drive;
pub mod markup;
pub mod pattern;
pub mod picture;
pub mod place;
pub mod replay;
pub mod skin;
pub mod system;
pub mod touch;
pub mod trace;
pub mod tree;
