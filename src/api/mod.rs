// SPDX-License-Identifier: Apache-2.0

//! The API around the pipelines: `/ws/sdk`, the REST routes, the data
//! channel's commands and their wire contract.

pub mod app_lock;
pub mod app_rpc;
pub mod apps;
pub mod guard;
pub mod logs;
pub mod protocol;
pub mod rest;
pub mod sdk;
pub mod sidecar;
pub mod sounds;
pub mod uploads;
pub mod volume;
