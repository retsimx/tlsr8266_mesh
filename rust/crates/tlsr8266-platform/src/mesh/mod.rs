//! The proprietary mesh runtime: queues, codec, addressing, node liveness,
//! status, responses, routing, administration and the async tasks.
//!
//! `tlsr8266-radio` only validates RF/LL frames and moves bytes; every
//! address, sequence, relay, ACK, retry and status decision is made here.

pub mod addressing;
pub mod admin;
pub mod codec;
pub(crate) mod events;
pub mod legacy;
pub mod node;
pub mod observations;
pub mod pairing;
pub mod persistence;
pub mod queues;
pub mod repair;
pub mod response;
pub mod router;
pub mod runtime;
pub mod security;
pub mod tx;
