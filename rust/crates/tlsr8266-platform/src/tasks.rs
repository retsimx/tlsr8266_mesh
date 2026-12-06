//! Concrete task-wrapper macro.
//!
//! The platform owns the loop bodies; the wrappers have to be stamped where a
//! product's concrete type is known, because Embassy allocates one static task
//! pool per wrapper. The macro therefore emits the four wrappers *and* the
//! [`crate::runtime::PlatformTaskSet`] implementation the runtime spawns them
//! through, so a product never writes the spawn plumbing itself.

/// Stamp concrete Embassy wrappers in a scoped module for a product ZST.
///
/// This macro is intentionally module-scoped so multiple products can expose
/// independent wrappers in the same binary without a runtime registry. The
/// wrappers call the platform runtime directly: the firmware spawns them and
/// never implements the loops itself.
///
/// There is no `heartbeat` wrapper: the heartbeat is the main-loop counter
/// (`crate::runtime::HEARTBEAT`), not a task, and the pending task that used to
/// stand in for one was never spawned.
///
/// # Contract
///
/// - **Owner**: platform; expanded by `entry!` — a product does not invoke it directly.
/// - **Context**: compile time; the wrappers run as Embassy tasks.
/// - **Blocking**: n/a — a macro; the task bodies await only platform queues.
/// - **Allocation**: no heap; one static Embassy task pool per wrapper (four).
/// - **Errors**: a second expansion for the same product is a duplicate-impl compile error.
/// - **Mutates**: defines `pub mod $mod_name` and `impl PlatformTaskSet for $product`.
#[macro_export]
macro_rules! define_platform_tasks {
    ($mod_name:ident, $product:ty) => {
        pub mod $mod_name {
            use super::*;

            #[embassy_executor::task]
            pub async fn mesh_rx() {
                $crate::mesh::runtime::mesh_rx_loop::<$product>().await;
            }

            #[embassy_executor::task]
            pub async fn mesh_tx() {
                $crate::mesh::runtime::mesh_tx_loop::<$product>().await;
            }

            #[embassy_executor::task]
            pub async fn uart_rx() {
                $crate::uart::runtime::uart_rx_loop::<$product>().await;
            }

            #[embassy_executor::task]
            pub async fn uart_tx() {
                $crate::uart::runtime::uart_tx_loop::<$product>().await;
            }

            /// The boot task set the platform runtime starts.
            ///
            /// Each method owns the `SpawnToken` its wrapper returns, so the
            /// runtime never has to name a product-specific task type.
            impl $crate::runtime::PlatformTaskSet for $product {
                fn spawn_mesh_tx(spawner: &$crate::runtime::Spawner) {
                    $crate::runtime::spawn_boot_task(spawner, "mesh_tx", mesh_tx());
                }

                fn spawn_mesh_rx(spawner: &$crate::runtime::Spawner) {
                    $crate::runtime::spawn_boot_task(spawner, "mesh_rx", mesh_rx());
                }

                fn spawn_uart_rx(spawner: &$crate::runtime::Spawner) {
                    $crate::runtime::spawn_boot_task(spawner, "uart_rx", uart_rx());
                }

                fn spawn_uart_tx(spawner: &$crate::runtime::Spawner) {
                    $crate::runtime::spawn_boot_task(spawner, "uart_tx", uart_tx());
                }
            }
        }
    };
}
