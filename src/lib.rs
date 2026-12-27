//! [FABRIK] inverse kinematics implementation for [Bevy].
//!
//! [FABRIK]: https://www.andreasaristidou.com/FABRIK.html
//! [Bevy]: https://bevyengine.org

mod chain;
mod constraint;
mod util;

use bevy::prelude::*;
use bevy::transform::TransformSystems;

pub use crate::chain::IkChain;
pub use crate::constraint::{SwingConstraint, TwistConstraint};

fn ik_solve(
    mut chain_query: Query<(Entity, &mut IkChain)>,
    mut link_query: Query<(
        Option<&ChildOf>,
        &mut Transform,
        &GlobalTransform,
        Option<&SwingConstraint>,
        Option<&TwistConstraint>,
    )>,
) {
    // TODO: Multi-chain structures
    for (entity, chain) in chain_query.iter_mut() {
        if let Err(e) = chain.solve(&entity, &mut link_query) {
            warn!("Failed to solve IK chain: {:?}", e);
        }
    }
}

/// Set enum for the systems relating to inverse kinematics
#[derive(Debug, Hash, PartialEq, Eq, Clone, SystemSet)]
pub enum IkSystem {
    /// Solves inverse kinematics chains
    Solve,
}

/// [`Plugin`] for inverse kinematics. Needs to be added to the [`App`] for
/// [`IkChain`] components to solve and apply transforms.
pub struct InverseKinematicsPlugin;

impl Plugin for InverseKinematicsPlugin {
    #[rustfmt::skip]
    fn build(&self, app: &mut App) {
        app.register_type::<IkChain>()
            .register_type::<SwingConstraint>()
            .register_type::<TwistConstraint>()
            .add_systems(PostUpdate, (
                ik_solve,
            ).after(TransformSystems::Propagate).in_set(IkSystem::Solve)
        );
    }
}
