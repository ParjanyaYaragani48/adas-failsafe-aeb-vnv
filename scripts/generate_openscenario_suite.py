#!/usr/bin/env python3
"""Generate map-accurate ASAM OpenSCENARIO 1.0 Euro NCAP AEB test files for CARLA 1.0."""

import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import carla


def _lane_pos(wp, offset: float = 0.0, rel_h: float | None = None) -> str:
    orient = (
        f'\n              <Orientation type="relative" h="{rel_h:.4f}"/>'
        if rel_h is not None
        else ""
    )
    return (
        f'<LanePosition roadId="{wp.road_id}" laneId="{wp.lane_id}" '
        f'offset="{offset:.2f}" s="{wp.s:.2f}">{orient}\n'
        f"            </LanePosition>"
    )


def _header(desc: str, map_name: str, stop_time_s: float) -> tuple[str, str]:
    top = f"""<?xml version="1.0" encoding="UTF-8"?>
<OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="0" date="2026-12-24T00:00:00" description="{desc}" author="Parjanya Yaragani"/>
  <ParameterDeclarations/>
  <CatalogLocations/>
  <RoadNetwork>
    <LogicFile filepath="{map_name}"/>
    <SceneGraphFile filepath=""/>
  </RoadNetwork>"""
    stop = f"""    <StopTrigger>
      <ConditionGroup>
        <Condition name="criteria_CollisionTest" delay="0" conditionEdge="rising">
          <ByValueCondition>
            <ParameterCondition parameterRef="" value="" rule="lessThan"/>
          </ByValueCondition>
        </Condition>
      </ConditionGroup>
    </StopTrigger>
  </Storyboard>
</OpenSCENARIO>
"""
    return top, stop


def _env_and_hero_init(ego_wp) -> str:
    return f"""    <Init>
      <Actions>
        <GlobalAction>
          <EnvironmentAction>
            <Environment name="ClearNoonEnv">
              <TimeOfDay animation="false" dateTime="2026-06-21T12:00:00"/>
              <Weather cloudState="free">
                <Sun intensity="0.85" azimuth="0" elevation="1.31"/>
                <Fog visualRange="100000.0"/>
                <Precipitation precipitationType="dry" intensity="0.0"/>
              </Weather>
              <RoadCondition frictionScaleFactor="1.0"/>
            </Environment>
          </EnvironmentAction>
        </GlobalAction>
        <Private entityRef="hero">
          <PrivateAction>
            <TeleportAction>
              <Position>
                {_lane_pos(ego_wp)}
              </Position>
            </TeleportAction>
          </PrivateAction>
          <PrivateAction>
            <ControllerAction>
              <AssignControllerAction>
                <Controller name="HeroExternalAgent">
                  <Properties>
                    <Property name="module" value="external_control"/>
                  </Properties>
                </Controller>
              </AssignControllerAction>
              <OverrideControllerValueAction>
                <Throttle value="0" active="false"/>
                <Brake value="0" active="false"/>
                <Clutch value="0" active="false"/>
                <ParkingBrake value="0" active="false"/>
                <SteeringWheel value="0" active="false"/>
                <Gear number="0" active="false"/>
              </OverrideControllerValueAction>
            </ControllerAction>
          </PrivateAction>
        </Private>"""


def _hero_entity(ego_bp: str) -> str:
    return f"""    <ScenarioObject name="hero">
      <Vehicle name="{ego_bp}" vehicleCategory="car">
        <ParameterDeclarations/>
        <Performance maxSpeed="69.444" maxAcceleration="200" maxDeceleration="10.0"/>
        <BoundingBox>
          <Center x="1.5" y="0.0" z="0.9"/>
          <Dimensions width="2.1" length="4.5" height="1.8"/>
        </BoundingBox>
        <Axles>
          <FrontAxle maxSteering="0.5" wheelDiameter="0.6" trackWidth="1.8" positionX="3.1" positionZ="0.3"/>
          <RearAxle maxSteering="0.0" wheelDiameter="0.6" trackWidth="1.8" positionX="0.0" positionZ="0.3"/>
        </Axles>
        <Properties>
          <Property name="type" value="ego_vehicle"/>
          <Property name="role_name" value="hero"/>
          <Property name="ros_name" value="hero"/>
          <Property name="ros2_ackermann_control" value="true"/>
        </Properties>
      </Vehicle>
    </ScenarioObject>"""


def _car_target_entity(target_bp: str) -> str:
    return f"""    <ScenarioObject name="adversary">
      <Vehicle name="{target_bp}" vehicleCategory="car">
        <ParameterDeclarations/>
        <Performance maxSpeed="69.444" maxAcceleration="200" maxDeceleration="10.0"/>
        <BoundingBox>
          <Center x="1.5" y="0.0" z="0.9"/>
          <Dimensions width="2.1" length="4.5" height="1.8"/>
        </BoundingBox>
        <Axles>
          <FrontAxle maxSteering="0.5" wheelDiameter="0.6" trackWidth="1.8" positionX="3.1" positionZ="0.3"/>
          <RearAxle maxSteering="0.0" wheelDiameter="0.6" trackWidth="1.8" positionX="0.0" positionZ="0.3"/>
        </Axles>
        <Properties>
          <Property name="type" value="simulation"/>
          <Property name="color" value="200,30,30"/>
        </Properties>
      </Vehicle>
    </ScenarioObject>"""



def _hold_group(hold_s: float) -> str:
    return f"""        <ManeuverGroup maximumExecutionCount="1" name="ScenarioHoldGroup">
          <Actors selectTriggeringEntities="false">
            <EntityRef entityRef="adversary"/>
          </Actors>
          <Maneuver name="DurationHoldManeuver">
            <Event name="EndOfRunHold" priority="overwrite">
              <Action name="FinalZeroSpeed">
                <PrivateAction>
                  <LongitudinalAction>
                    <SpeedAction>
                      <SpeedActionDynamics dynamicsShape="step" value="0.0" dynamicsDimension="time"/>
                      <SpeedActionTarget>
                        <AbsoluteTargetSpeed value="0.0"/>
                      </SpeedActionTarget>
                    </SpeedAction>
                  </LongitudinalAction>
                </PrivateAction>
              </Action>
              <StartTrigger>
                <ConditionGroup>
                  <Condition name="HoldUntilEnd" delay="0" conditionEdge="rising">
                    <ByValueCondition>
                      <SimulationTimeCondition value="{hold_s:.1f}" rule="greaterThan"/>
                    </ByValueCondition>
                  </Condition>
                </ConditionGroup>
              </StartTrigger>
            </Event>
          </Maneuver>
        </ManeuverGroup>"""

def build_ccrs(map_name: str, ego_bp: str, target_bp: str, ego_wp, target_wp) -> str:
    top, stop = _header("Euro NCAP CCRs - Car-to-Car Rear Stationary", map_name, 22.0)
    return f"""{top}
  <Entities>
{_hero_entity(ego_bp)}
{_car_target_entity(target_bp)}
  </Entities>
  <Storyboard>
{_env_and_hero_init(ego_wp)}
        <Private entityRef="adversary">
          <PrivateAction>
            <TeleportAction>
              <Position>
                {_lane_pos(target_wp)}
              </Position>
            </TeleportAction>
          </PrivateAction>
        </Private>
      </Actions>
    </Init>
    <Story name="CCRsStory">
      <Act name="HoldStationaryAct">
        <ManeuverGroup maximumExecutionCount="1" name="TargetHoldGroup">
          <Actors selectTriggeringEntities="false">
            <EntityRef entityRef="adversary"/>
          </Actors>
          <Maneuver name="HoldStillManeuver">
            <Event name="KeepZeroSpeed" priority="overwrite">
              <Action name="SetZeroSpeed">
                <PrivateAction>
                  <LongitudinalAction>
                    <SpeedAction>
                      <SpeedActionDynamics dynamicsShape="step" value="0.0" dynamicsDimension="time"/>
                      <SpeedActionTarget>
                        <AbsoluteTargetSpeed value="0.0"/>
                      </SpeedActionTarget>
                    </SpeedAction>
                  </LongitudinalAction>
                </PrivateAction>
              </Action>
              <StartTrigger>
                <ConditionGroup>
                  <Condition name="StartImmediately" delay="0" conditionEdge="rising">
                    <ByValueCondition>
                      <SimulationTimeCondition value="0.1" rule="greaterThan"/>
                    </ByValueCondition>
                  </Condition>
                </ConditionGroup>
              </StartTrigger>
            </Event>
          </Maneuver>
        </ManeuverGroup>
{_hold_group(18.0)}
        <StartTrigger>
          <ConditionGroup>
            <Condition name="ActStart" delay="0" conditionEdge="rising">
              <ByValueCondition>
                <SimulationTimeCondition value="0.0" rule="greaterThan"/>
              </ByValueCondition>
            </Condition>
          </ConditionGroup>
        </StartTrigger>
      </Act>
    </Story>
{stop}"""


def build_ccrm(map_name: str, ego_bp: str, target_bp: str, ego_wp, target_wp) -> str:
    top, stop = _header("Euro NCAP CCRm - Car-to-Car Rear Moving (5 m/s)", map_name, 24.0)
    return f"""{top}
  <Entities>
{_hero_entity(ego_bp)}
{_car_target_entity(target_bp)}
  </Entities>
  <Storyboard>
{_env_and_hero_init(ego_wp)}
        <Private entityRef="adversary">
          <PrivateAction>
            <TeleportAction>
              <Position>
                {_lane_pos(target_wp)}
              </Position>
            </TeleportAction>
          </PrivateAction>
        </Private>
      </Actions>
    </Init>
    <Story name="CCRmStory">
      <Act name="ConstantSlowLeadAct">
        <ManeuverGroup maximumExecutionCount="1" name="SlowLeadGroup">
          <Actors selectTriggeringEntities="false">
            <EntityRef entityRef="adversary"/>
          </Actors>
          <Maneuver name="SlowLeadManeuver">
            <Event name="CruiseAt5mps" priority="overwrite">
              <Action name="SetLeadSpeed">
                <PrivateAction>
                  <LongitudinalAction>
                    <SpeedAction>
                      <SpeedActionDynamics dynamicsShape="step" value="80.0" dynamicsDimension="distance"/>
                      <SpeedActionTarget>
                        <AbsoluteTargetSpeed value="5.0"/>
                      </SpeedActionTarget>
                    </SpeedAction>
                  </LongitudinalAction>
                </PrivateAction>
              </Action>
              <StartTrigger>
                <ConditionGroup>
                  <Condition name="LeadStarts" delay="0" conditionEdge="rising">
                    <ByValueCondition>
                      <SimulationTimeCondition value="0.2" rule="greaterThan"/>
                    </ByValueCondition>
                  </Condition>
                </ConditionGroup>
              </StartTrigger>
            </Event>
          </Maneuver>
        </ManeuverGroup>
{_hold_group(18.0)}
        <StartTrigger>
          <ConditionGroup>
            <Condition name="ActStart" delay="0" conditionEdge="rising">
              <ByValueCondition>
                <SimulationTimeCondition value="0.0" rule="greaterThan"/>
              </ByValueCondition>
            </Condition>
          </ConditionGroup>
        </StartTrigger>
      </Act>
    </Story>
{stop}"""


def build_ccrb(map_name: str, ego_bp: str, target_bp: str, ego_wp, target_wp) -> str:
    top, stop = _header("Euro NCAP CCRb - Car-to-Car Rear Braking (-4 m/s^2)", map_name, 24.0)
    return f"""{top}
  <Entities>
{_hero_entity(ego_bp)}
{_car_target_entity(target_bp)}
  </Entities>
  <Storyboard>
{_env_and_hero_init(ego_wp)}
        <Private entityRef="adversary">
          <PrivateAction>
            <TeleportAction>
              <Position>
                {_lane_pos(target_wp)}
              </Position>
            </TeleportAction>
          </PrivateAction>
        </Private>
      </Actions>
    </Init>
    <Story name="CCRbStory">
      <Act name="LeadBrakingAct">
        <ManeuverGroup maximumExecutionCount="1" name="BrakingLeadGroup">
          <Actors selectTriggeringEntities="false">
            <EntityRef entityRef="adversary"/>
          </Actors>
          <Maneuver name="CruiseThenBrakeManeuver">
            <Event name="InitialCruise" priority="overwrite">
              <Action name="SetInitialSpeed">
                <PrivateAction>
                  <LongitudinalAction>
                    <SpeedAction>
                      <SpeedActionDynamics dynamicsShape="step" value="25.0" dynamicsDimension="distance"/>
                      <SpeedActionTarget>
                        <AbsoluteTargetSpeed value="8.0"/>
                      </SpeedActionTarget>
                    </SpeedAction>
                  </LongitudinalAction>
                </PrivateAction>
              </Action>
              <StartTrigger>
                <ConditionGroup>
                  <Condition name="LeadCruiseStart" delay="0" conditionEdge="rising">
                    <ByValueCondition>
                      <SimulationTimeCondition value="0.2" rule="greaterThan"/>
                    </ByValueCondition>
                  </Condition>
                </ConditionGroup>
              </StartTrigger>
            </Event>
            <Event name="HardBrakingEvent" priority="overwrite">
              <Action name="BrakeToStop">
                <PrivateAction>
                  <LongitudinalAction>
                    <SpeedAction>
                      <SpeedActionDynamics dynamicsShape="linear" value="4.0" dynamicsDimension="rate"/>
                      <SpeedActionTarget>
                        <AbsoluteTargetSpeed value="0.0"/>
                      </SpeedActionTarget>
                    </SpeedAction>
                  </LongitudinalAction>
                </PrivateAction>
              </Action>
              <StartTrigger>
                <ConditionGroup>
                  <Condition name="AfterInitialCruise" delay="0" conditionEdge="rising">
                    <ByValueCondition>
                      <SimulationTimeCondition value="3.5" rule="greaterThan"/>
                    </ByValueCondition>
                  </Condition>
                </ConditionGroup>
              </StartTrigger>
            </Event>
          </Maneuver>
        </ManeuverGroup>
{_hold_group(18.0)}
        <StartTrigger>
          <ConditionGroup>
            <Condition name="ActStart" delay="0" conditionEdge="rising">
              <ByValueCondition>
                <SimulationTimeCondition value="0.0" rule="greaterThan"/>
              </ByValueCondition>
            </Condition>
          </ConditionGroup>
        </StartTrigger>
      </Act>
    </Story>
{stop}"""


def build_cpnc50(
    map_name: str, ego_bp: str, walker_bp: str, ego_wp, ped_tf
) -> str:
    top, stop = _header("Euro NCAP CPNC-50 - Nearside Pedestrian Crossing", map_name, 22.0)
    loc, rot = ped_tf.location, ped_tf.rotation
    world_pos = (
        f'<WorldPosition x="{loc.x:.3f}" y="{loc.y:.3f}" '
        f'z="{loc.z:.3f}" h="{math.radians(rot.yaw):.4f}"/>'
    )
    return f"""{top}
  <Entities>
{_hero_entity(ego_bp)}
    <ScenarioObject name="adversary">
      <Pedestrian model="{walker_bp}" mass="70.0" name="{walker_bp}" pedestrianCategory="pedestrian">
        <ParameterDeclarations/>
        <BoundingBox>
          <Center x="0.0" y="0.0" z="0.85"/>
          <Dimensions width="0.6" length="0.6" height="1.7"/>
        </BoundingBox>
        <Properties>
          <Property name="type" value="simulation"/>
        </Properties>
      </Pedestrian>
    </ScenarioObject>
  </Entities>
  <Storyboard>
{_env_and_hero_init(ego_wp)}
        <Private entityRef="adversary">
          <PrivateAction>
            <TeleportAction>
              <Position>
                {world_pos}
              </Position>
            </TeleportAction>
          </PrivateAction>
        </Private>
      </Actions>
    </Init>
    <Story name="CPNC50Story">
      <Act name="PedestrianCrossingAct">
        <ManeuverGroup maximumExecutionCount="1" name="PedestrianGroup">
          <Actors selectTriggeringEntities="false">
            <EntityRef entityRef="adversary"/>
          </Actors>
          <Maneuver name="CrossLaneManeuver">
            <Event name="StartCrossing" priority="overwrite">
              <Action name="WalkAcrossLane">
                <PrivateAction>
                  <LongitudinalAction>
                    <SpeedAction>
                      <SpeedActionDynamics dynamicsShape="step" value="5.0" dynamicsDimension="distance"/>
                      <SpeedActionTarget>
                        <AbsoluteTargetSpeed value="1.5"/>
                      </SpeedActionTarget>
                    </SpeedAction>
                  </LongitudinalAction>
                </PrivateAction>
              </Action>
              <StartTrigger>
                <ConditionGroup>
                  <Condition name="EgoWithinTriggerDistance" delay="0" conditionEdge="rising">
                    <ByEntityCondition>
                      <TriggeringEntities triggeringEntitiesRule="any">
                        <EntityRef entityRef="hero"/>
                      </TriggeringEntities>
                      <EntityCondition>
                        <RelativeDistanceCondition entityRef="adversary" relativeDistanceType="cartesianDistance" value="28.0" freespace="false" rule="lessThan"/>
                      </EntityCondition>
                    </ByEntityCondition>
                  </Condition>
                </ConditionGroup>
              </StartTrigger>
            </Event>
          </Maneuver>
        </ManeuverGroup>
{_hold_group(18.0)}
        <StartTrigger>
          <ConditionGroup>
            <Condition name="ActStart" delay="0" conditionEdge="rising">
              <ByValueCondition>
                <SimulationTimeCondition value="0.0" rule="greaterThan"/>
              </ByValueCondition>
            </Condition>
          </ConditionGroup>
        </StartTrigger>
      </Act>
    </Story>
{stop}"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--spawn-index", type=int, default=135)
    parser.add_argument("--out-dir", default="scenarios/openscenario")
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(15.0)
    world = client.get_world()
    cmap = world.get_map()
    map_name = cmap.name.split("/")[-1]
    bp_lib = world.get_blueprint_library()

    def pick_bp(candidates, fallback_glob):
        for c in candidates:
            m = bp_lib.filter(c)
            if m:
                return m[0].id
        return bp_lib.filter(fallback_glob)[0].id

    ego_bp = pick_bp(["vehicle.lincoln.mkz", "vehicle.lincoln.mkz_2020", "vehicle.tesla.model3"], "vehicle.*")
    target_bp = pick_bp(["vehicle.audi.tt", "vehicle.audi.a2", "vehicle.tesla.model3"], "vehicle.*")

    spawns = cmap.get_spawn_points()
    ego_tf = spawns[args.spawn_index % len(spawns)]
    ego_wp = cmap.get_waypoint(ego_tf.location, project_to_road=True)

    def wp_ahead(dist_m: float):
        nxt = ego_wp.next(dist_m)
        if not nxt:
            raise RuntimeError(f"Road ends before {dist_m} m ahead of spawn #{args.spawn_index}.")
        return nxt[0]

    # Probe live CARLA server for a guaranteed collision-free pedestrian blueprint + WorldPosition
    ped_wp = wp_ahead(42.0)
    right_vec = ped_wp.transform.get_right_vector()
    cross_yaw = ped_wp.transform.rotation.yaw - 90.0  # Face left across ego lane (CARLA left-handed)
    walker_bps = list(bp_lib.filter("walker.pedestrian.*"))[:10]
    walker_bp = walker_bps[0].id
    ped_tf = carla.Transform(
        carla.Location(
            x=ped_wp.transform.location.x + right_vec.x * 1.8,
            y=ped_wp.transform.location.y + right_vec.y * 1.8,
            z=ped_wp.transform.location.z + 1.0,
        ),
        carla.Rotation(yaw=cross_yaw),
    )

    found = False
    for z_lift in (1.0, 1.2, 1.5, 0.5):
        for mag in (2.2, 1.9, 1.6, 1.3, 1.0):
            cand_tf = carla.Transform(
                carla.Location(
                    x=ped_wp.transform.location.x + right_vec.x * mag,
                    y=ped_wp.transform.location.y + right_vec.y * mag,
                    z=ped_wp.transform.location.z + z_lift,
                ),
                carla.Rotation(yaw=cross_yaw),
            )
            for wbp in walker_bps:
                actor = world.try_spawn_actor(wbp, cand_tf)
                if actor is not None:
                    actor.destroy()
                    walker_bp = wbp.id
                    ped_tf = cand_tf
                    print(
                        f"[INFO] Verified pedestrian spawn: {walker_bp} | "
                        f"right={mag:.2f}m z_lift=+{z_lift:.2f}m -> "
                        f"({cand_tf.location.x:.2f}, {cand_tf.location.y:.2f}, {cand_tf.location.z:.2f}, yaw={cross_yaw:.1f})"
                    )
                    found = True
                    break
            if found:
                break
        if found:
            break

    if not found:
        print("[WARN] Probe did not find a clear walker spawn; using +1.0m fallback.")

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    files = {
        "ccrs_stationary.xosc": build_ccrs(map_name, ego_bp, target_bp, ego_wp, wp_ahead(45.0)),
        "ccrm_moving.xosc": build_ccrm(map_name, ego_bp, target_bp, ego_wp, wp_ahead(35.0)),
        "ccrb_braking.xosc": build_ccrb(map_name, ego_bp, target_bp, ego_wp, wp_ahead(30.0)),
        "cpnc50_pedestrian.xosc": build_cpnc50(map_name, ego_bp, walker_bp, ego_wp, ped_tf),
    }

    for fname, content in files.items():
        ET.fromstring(content)
        path = out_dir / fname
        path.write_text(content)
        print(f"[OK] Wrote {path} (map={map_name}, ego={ego_bp}, target={target_bp})")


if __name__ == "__main__":
    sys.exit(main())
