use particle_filter::{
    MapInput,
    angle::{Angle, Degrees},
    irobot_create3::Bump,
    pose::RobotPose,
    pt,
};

fn main() -> anyhow::Result<()> {
    let map_inputs = [
        MapInput::Pose(RobotPose::default()),
        MapInput::Pose(RobotPose {
            pos: pt!(1.5, 2.3),
            theta: Degrees::new(90.0).radians(),
        }),
        Bump::FrontCenter.obstacle_at(),
        Bump::FrontLeft.obstacle_at(),
        Bump::FrontRight.obstacle_at(),
        Bump::Left.obstacle_at(),
        Bump::Right.obstacle_at(),
    ];
    for map_input in map_inputs {
        let json = format!("{map_input}");
        println!("{json}");
    }
    Ok(())
}
