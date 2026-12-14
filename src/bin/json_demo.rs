use particle_filter::{BitGridMap, clear_path_graph::ClearPathGraph};
use bit_slam_nodes::bit_slam_nodes::OnPathMsg;

const TEST_MAP_316: &str = r#"{"obstacles":{"bits":{"bits":[216172783188049920,35701915648,549755813921,18014398509481984,274877923328,2251799813718016,72057594037927936,0,0,9223372036854775808,0,2305843009213693952,8796093022210,536870912,162160372911964208]},"bounds":{"min":{"coords":[-15,-21]},"max":{"coords":[24,2]}}},"spaces":{"bits":{"bits":[9223372036984799232,9006312343995391,17293259623443853056,1125075206013439,18446726482060247024,17870424058894221375,18445618105116786175,18158654434844835855,18446743938451636223,18176105883602192143,18446744009284517887,18412967076504265215,18446744057066553343,13835620902156329087,18311631686976081919,70300827910175,2305843009219952671,0]},"bounds":{"min":{"coords":[-16,-22]},"max":{"coords":[25,3]}}},"shadow":{"bits":{"bits":[4685252]},"bounds":{"min":{"coords":[-2,-2]},"max":{"coords":[2,2]}}},"square_size_m":0.1,"brand_new":false,"space_contiguous":true}"#;

fn main() -> anyhow::Result<()> {
    let map = serde_json::from_str::<BitGridMap>(TEST_MAP_316)?;
    let graph = ClearPathGraph::corner_graph(&map);
    let current = graph.vertices().next().ok_or(anyhow::anyhow!("oops"))?;
    let path = graph.shortest_frontier_path_from(*current).ok_or(anyhow::anyhow!("oops"))?;
    let msg = Some(OnPathMsg::new(path[0], path[1], &map));
    
    let json = serde_json::to_string(&msg)?;
    println!("{json}");
    let json_none = serde_json::to_string(&None::<Option<OnPathMsg>>)?;
    println!("{json_none}");

    let rebuilt1 = serde_json::from_str::<Option<OnPathMsg>>(&json)?;
    assert_eq!(rebuilt1, msg);

    let rebuilt2 = serde_json::from_str::<OnPathMsg>(&json)?;
    assert_eq!(Some(rebuilt2), msg);
    Ok(())
}