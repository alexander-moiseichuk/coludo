//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What the avionics binary and the on-board benches share.

pub mod allocator;
pub mod buses;
// the Glider Command Language lives in crates/gcl (shared with proper); `firmware::gcl` keeps its path
pub use gcl;
pub mod sd;
pub mod thermal;
pub mod threads;
pub mod time;
pub mod video;
