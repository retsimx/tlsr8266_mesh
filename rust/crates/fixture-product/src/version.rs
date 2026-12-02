//! This fixture image's build version.
//!
//! The build driver reads `BUILD_VERSION` from the `--version-file` it is
//! given; the fixture points that flag at this file so the image carries a
//! version of its own instead of the lamp's.

pub const BUILD_VERSION: u32 = 1;
