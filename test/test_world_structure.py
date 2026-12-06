from pathlib import Path
import math
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def test_world_contains_twelve_unique_agents_on_paper_dodecagon():
    root = ET.parse(ROOT / "worlds" / "twelve_robots.sdf").getroot()
    includes = root.findall(".//include")
    names = [node.findtext("name") for node in includes]
    assert len(names) == 12
    assert names == [f"agent_{i:02d}" for i in range(1, 13)]
    poses = [node.findtext("pose").split() for node in includes]
    xy = [(float(p[0]), float(p[1])) for p in poses]
    center = (100.0, 0.0)
    radii = [math.hypot(x - center[0], y - center[1]) for x, y in xy]
    assert all(abs(r - 100.0) < 1e-6 for r in radii)


def test_model_has_ground_truth_odometry_plugin():
    root = ET.parse(ROOT / "models" / "omni_robot" / "model.sdf").getroot()
    plugin = root.find(".//plugin[@name='gz::sim::systems::OdometryPublisher']")
    assert plugin is not None
    assert plugin.findtext("odom_frame") == "world"
    assert plugin.findtext("dimensions") == "2"


def test_bridge_has_odom_and_tf_for_each_agent():
    text = (ROOT / "config" / "bridge.yaml").read_text()
    for i in range(1, 13):
        agent = f"agent_{i:02d}"
        assert f"ros_topic_name: /{agent}/odom" in text
        assert f"gz_topic_name: /model/{agent}/pose" in text


def test_paper_scenario_parameters_are_preserved():
    text = (ROOT / "config" / "paper_scenario.yaml").read_text()
    assert "agent_count: 12" in text
    assert "collision_distance: 12.0" in text
    assert "measurement_disturbance_bound: 0.05" in text
