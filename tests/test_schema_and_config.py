"""Тесты схемы 25 колонок CSV, констант Config F, канонических путей карт и CLI-совместимости."""

from __future__ import annotations

import csv
from pathlib import Path
import subprocess
import sys
from types import ModuleType, SimpleNamespace
import importlib

import pytest

from hara_lcc import config
from hara_lcc.simulation import campaign as campaign_mod
from hara_lcc.simulation.assets import resolve_map_assets
from hara_lcc.simulation.campaign import (
    build_arg_parser,
    parse_run_ids,
    pause_world_synchronous,
    run_campaign,
    shutdown_carla_server,
)
from hara_lcc.simulation.physics import configure_ego_physics, configure_target_physics


def test_csv_schema_has_exact_25_columns_and_matches_baseline(baseline_csv_path: Path):
    expected = [
        'run_id',
        'subclass',
        'driver_post_shock_mode',
        'shock_duration_sec',
        'side_collision',
        'delta_v_ego_mps',
        'delta_v_target_mps',
        'effective_side_dv_mps',
        'sev_side',
        'barrier_collision',
        'barrier_collision_actor',
        'barrier_impact_type',
        'barrier_impact_mps',
        'sev_barrier',
        'ditch_departure_actor',
        'departure_speed_mps',
        'road_perp_speed_mps',
        'encroachment_angle_deg',
        'vehicle_lat_skid_mps',
        'sideslip_angle_deg',
        'departure_yaw_rate_deg_s',
        'ditch_mechanism',
        'sev_ditch',
        'severity',
        'scenario_outcome',
    ]
    assert len(config.CSV_FIELDNAMES) == 25
    assert config.CSV_FIELDNAMES == expected

    with open(baseline_csv_path, mode='r', encoding='utf-8-sig') as f:
        reader = csv.reader(f)
        header = next(reader)
    assert header == config.CSV_FIELDNAMES


def test_frame_log_schema_has_61_columns_and_matches_baseline(project_root: Path):
    assert len(config.FRAME_LOG_FIELDNAMES) == 61
    assert config.FRAME_LOG_FIELDNAMES[0] == 'frame'
    assert 'ego_in_ditch' in config.FRAME_LOG_FIELDNAMES
    assert 'target_in_ditch' in config.FRAME_LOG_FIELDNAMES

    sample_logs = sorted((project_root / "results" / "frame_logs").glob("*.csv"))
    if sample_logs:
        with open(sample_logs[0], mode='r', encoding='utf-8') as f:
            header = next(csv.reader(f))
        assert header == config.FRAME_LOG_FIELDNAMES


def test_config_f_and_geometry_invariants():
    assert config.EGO_MASS == 3490.0
    assert config.TARGET_MASS_DEFAULT == 1480.0
    assert config.RESTITUTION_E == 0.15
    assert config.ASPHALT_TIRE_FRICTION_SCALE == 1.05
    assert config.GRAVEL_TIRE_FRICTION_SCALE == 0.57
    assert config.USE_SWEEP_WHEEL_COLLISION is True
    assert config.EGO_FRONT_BRAKE_TORQUE_NM == 3800.0
    assert config.EGO_REAR_BRAKE_TORQUE_NM == 2050.0
    assert config.TARGET_FRONT_BRAKE_NM_PER_KG == 1.00
    assert config.TARGET_REAR_BRAKE_NM_PER_KG == 0.54
    assert config.SHOULDER_START_Y == 7.50
    assert config.FRICTION_TRIGGER_BOX_LEFT_Y == 8.50
    assert config.FRICTION_TRIGGER_BOX_RIGHT_Y == 32.00
    assert config.FRICTION_TRIGGER_CENTER_Y == 20.25
    assert config.FRICTION_TRIGGER_EXTENT_Y_CM == 1175.0
    assert config.DITCH_BOUNDARY_Y == 9.75
    assert config.BARRIER_FILTER_MAX_Y == 3.5
    assert config.DITCH_S1_TRACKING_VPERP_MPS == 2.0
    assert config.DITCH_S1_SKID_VLAT_MPS == 2.0
    assert config.DITCH_S2_TRIP_VDEP_MPS == 14.0
    assert config.DITCH_S2_TRIP_VLAT_MPS == 5.5
    assert config.DITCH_S2_BOTTOM_VPERP_MPS == 12.0
    assert config.DITCH_S3_NOSE_VPERP_MPS == 18.0
    assert config.PID_MAX_THROTTLE == 1.0
    assert config.SAFE_PASS_LANE_TOL_M == 0.35
    assert config.SAFE_PASS_VY_TOL_MPS == 0.35
    assert config.SAFE_PASS_YAW_TOL_DEG == 2.5
    assert config.SAFE_PASS_HOLD_SEC == 1.0


def test_canonical_map_assets_and_no_root_duplicates(project_root: Path):
    for removed in [
        "map.xodr",
        "map.snet",
        "map_ditch.xodr",
        "map_ditch.snet",
        "map_ditch.fbx",
        "maps/assets/map_example.xodr",
    ]:
        assert not (project_root / removed).exists(), f"Устаревший/дублирующий файл должен быть удалён: {removed}"

    assert (project_root / "maps" / "assets" / "map_ditch.Package.json").is_file()

    assets_dir, xodr_path = resolve_map_assets()
    assert Path(assets_dir).resolve() == (project_root / "maps" / "assets").resolve()
    assert Path(xodr_path).resolve() == (project_root / "maps" / "assets" / "map_ditch.xodr").resolve()


def test_resolve_map_assets_has_no_legacy_map_xodr_fallback(tmp_path: Path, monkeypatch):
    (tmp_path / "map.xodr").write_text("<OpenDRIVE/>", encoding="utf-8")
    monkeypatch.setattr("hara_lcc.simulation.assets.DEFAULT_MAPS_DIR", str(tmp_path))
    with pytest.raises(FileNotFoundError):
        resolve_map_assets(str(tmp_path))


def test_configure_vehicle_physics_config_f_mock():
    class _MockVehicle:
        def __init__(self):
            self.phys = SimpleNamespace(
                mass=0.0,
                use_sweep_wheel_collision=False,
                wheels=[SimpleNamespace(tire_friction=0.0, max_brake_torque=0.0) for _ in range(4)],
            )
            self.applied = False

        def get_physics_control(self):
            return self.phys

        def apply_physics_control(self, phys):
            self.phys = phys
            self.applied = True

    ego = _MockVehicle()
    configure_ego_physics(ego)
    assert ego.applied is True
    assert ego.phys.mass == 3490.0
    assert ego.phys.use_sweep_wheel_collision is True
    assert [w.tire_friction for w in ego.phys.wheels] == [1.05, 1.05, 1.05, 1.05]
    assert [w.max_brake_torque for w in ego.phys.wheels] == [3800.0, 3800.0, 2050.0, 2050.0]

    target = _MockVehicle()
    configure_target_physics(target, 1600.0)
    assert target.applied is True
    assert target.phys.mass == 1600.0
    assert target.phys.use_sweep_wheel_collision is True
    assert [w.tire_friction for w in target.phys.wheels] == [1.05, 1.05, 1.05, 1.05]
    assert [w.max_brake_torque for w in target.phys.wheels] == [1600.0, 1600.0, 864.0, 864.0]


def test_root_wrappers_and_utilities_backward_compatibility():
    runner_mod = importlib.import_module("runner")
    analyze_mod = importlib.import_module("analyze_results")
    install_mod = importlib.import_module("install_map_to_carla")
    friction_mod = importlib.import_module("test_shoulder_friction")

    # Проверяем CLI-флаги runner.py
    r_args = runner_mod.build_arg_parser().parse_args([
        "--subclass", "A",
        "--mode", "equal",
        "--driver-post-shock", "active",
        "--runs", "4",
        "--timestep", "0.01",
        "--seed", "42",
        "--output", "out.csv",
        "--clear",
    ])
    assert r_args.subclass == "A"
    assert r_args.driver_post_shock == "active"
    assert r_args.runs == 4
    assert r_args.clear is True

    # Проверяем CLI-флаги analyze_results.py (включая legacy --weight-c)
    a_args = analyze_mod.build_arg_parser().parse_args([
        "--input", "results/lcc_hara_results.csv",
        "--active-input", "results/active.csv",
        "--output-dir", "tmp_out",
        "--weight-a", "0.25",
        "--weight-b", "0.75",
        "--template", "templates/report_template.md",
    ])
    assert a_args.weight_a == 0.25
    assert a_args.weight_b == 0.75
    assert a_args.active_input == "results/active.csv"

    # Проверяем утилиты без запуска CARLA
    assert Path(install_mod.SOURCE_ASSETS_DIR).name == "assets"
    plateau = friction_mod.compute_steady_plateau_stats(
        [
            {"v_lon": 20.0, "s_along": 0.0, "decel_dvdt": 8.0},
            {"v_lon": 15.0, "s_along": 10.9, "decel_dvdt": 8.0},
            {"v_lon": 10.0, "s_along": 18.7, "decel_dvdt": 8.0},
        ],
        v_start=25.0,
    )
    assert plateau["n_window"] == 3
    assert plateau["a_med_g"] == pytest.approx(8.0 / 9.80665, rel=1e-4)


@pytest.mark.parametrize(
    "script_name",
    ["runner.py", "analyze_results.py", "install_map_to_carla.py", "test_shoulder_friction.py"],
)
def test_cold_start_cli_help_subprocesses(project_root: Path, script_name: str):
    proc = subprocess.run(
        [sys.executable, str(project_root / script_name), "--help"],
        cwd=str(project_root),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"{script_name} --help failed:\n{proc.stderr}"


def test_parse_run_ids_variants_and_validation():
    assert parse_run_ids(None, 200) is None
    assert parse_run_ids(["113"], 200) == {113}
    assert parse_run_ids(["24,49,113"], 200) == {24, 49, 113}
    assert parse_run_ids(["24", "49", "113-116"], 200) == {24, 49, 113, 114, 115, 116}
    assert parse_run_ids("113-115, 114", 200) == {113, 114, 115}

    with pytest.raises(ValueError, match="выходит за пределы"):
        parse_run_ids(["113"], 20)
    with pytest.raises(ValueError):
        parse_run_ids(["0"], 200)
    with pytest.raises(ValueError):
        parse_run_ids(["116-113"], 200)
    with pytest.raises(ValueError):
        parse_run_ids(["abc"], 200)

    runner_mod = importlib.import_module("runner")
    args = runner_mod.build_arg_parser().parse_args([
        "--runs", "200", "--mode", "equal", "--seed", "42", "--run-ids", "24,49", "113-116",
    ])
    assert parse_run_ids(args.run_ids, args.runs) == {24, 49, 113, 114, 115, 116}


def test_render_cli_flag_is_removed():
    parser = build_arg_parser()
    with pytest.raises(SystemExit):
        parser.parse_args(["--render"])


@pytest.mark.parametrize(
    ("fail_point", "exc_to_raise"),
    [
        (None, None),
        ("simulate", KeyboardInterrupt("ctrl-c")),
        ("manager_start", RuntimeError("unexpected failure")),
    ],
)
def test_run_campaign_lifecycle_map_physx_and_destroy_mock(
    tmp_path: Path,
    monkeypatch,
    fail_point,
    exc_to_raise,
):
    call_order: list[str] = []
    simulator_init_kwargs: list[dict] = []
    physx_calls: list[tuple[object, float]] = []
    pause_calls: list[tuple[object, float]] = []
    shutdown_calls: list[bool] = []
    manager_worlds: list[object] = []

    initial_world = SimpleNamespace(
        tag="initial_world",
        get_map=lambda: SimpleNamespace(name=f"/Game/Carla/Maps/{config.CARLA_MAP_NAME}"),
    )
    sim_world = SimpleNamespace(
        tag="simulator_world",
        get_map=lambda: SimpleNamespace(name=f"/Game/Carla/Maps/{config.CARLA_MAP_NAME}"),
    )

    class _FakeClient:
        def __init__(self, host, port):
            self.host = host
            self.port = port

        def set_timeout(self, timeout):
            self.timeout = timeout

        def get_world(self):
            return initial_world

    class _FakeCarlaSimulator:
        def __init__(self, **kwargs):
            call_order.append("simulator_init")
            simulator_init_kwargs.append(kwargs)
            self.world = sim_world

        def simulate(self, scene, maxSteps=None):
            call_order.append("simulate")
            if fail_point == "simulate":
                raise exc_to_raise

        def destroy(self):
            call_order.append("simulator_destroy")

    class _FakeScenario:
        def generate(self):
            return SimpleNamespace(params={"target_mass_kg": 1500.0}), 1

    class _FakeAutopilotManager:
        def __init__(self, client, world, subclass, driver_post_shock, dt, log_frames, target_mass):
            manager_worlds.append(world)
            self.driver_post_shock = driver_post_shock
            self.shock_duration_sec = 1.0
            self.shock_duration_ticks = 100
            self.side_collision_frame = None
            self.barrier_collision_frame = None
            self.delta_v_ego = 0.0
            self.delta_v_target = 0.0
            self.effective_side_delta_v = 0.0
            self.sev_side_val = 0
            self.barrier_impact_type = ""
            self.barrier_impact_speed = 0.0
            self.sev_barrier_val = 0
            self.configured = True
            self.frame_buffer = []

        def start(self):
            call_order.append("manager_start")
            if fail_point == "manager_start":
                raise exc_to_raise

        def stop(self):
            call_order.append("manager_stop")

        def get_barrier_collision_actor(self):
            return "None"

        def compute_ditch_metrics(self):
            return (0, "None", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, "")

    def _fake_configure_world_physx(world, timestep):
        call_order.append("configure_world_physx")
        physx_calls.append((world, timestep))

    def _fake_pause_world_synchronous(world, timestep):
        call_order.append("pause_world_synchronous")
        pause_calls.append((world, timestep))

    def _fake_shutdown_carla_server():
        call_order.append("shutdown_carla_server")
        shutdown_calls.append(True)
        return True

    fake_carla = ModuleType("carla")
    fake_carla.Client = _FakeClient

    fake_scenic = ModuleType("scenic")
    fake_scenic.scenarioFromFile = lambda path, params=None: _FakeScenario()

    fake_simulators = ModuleType("scenic.simulators")
    fake_scenic_carla = ModuleType("scenic.simulators.carla")
    fake_scenic_carla_sim = ModuleType("scenic.simulators.carla.simulator")
    fake_scenic_carla_sim.CarlaSimulator = _FakeCarlaSimulator

    monkeypatch.setitem(sys.modules, "carla", fake_carla)
    monkeypatch.setitem(sys.modules, "scenic", fake_scenic)
    monkeypatch.setitem(sys.modules, "scenic.simulators", fake_simulators)
    monkeypatch.setitem(sys.modules, "scenic.simulators.carla", fake_scenic_carla)
    monkeypatch.setitem(sys.modules, "scenic.simulators.carla.simulator", fake_scenic_carla_sim)

    monkeypatch.setattr(campaign_mod, "configure_world_physx", _fake_configure_world_physx)
    monkeypatch.setattr(campaign_mod, "pause_world_synchronous", _fake_pause_world_synchronous)
    monkeypatch.setattr(campaign_mod, "shutdown_carla_server", _fake_shutdown_carla_server)
    monkeypatch.setattr(campaign_mod, "AutopilotManager", _FakeAutopilotManager)
    monkeypatch.setattr(campaign_mod.time, "sleep", lambda _sec: None)

    out_csv = tmp_path / "campaign_mock.csv"
    args = build_arg_parser().parse_args([
        "--subclass", "B",
        "--runs", "1",
        "--timestep", "0.01",
        "--seed", "42",
        "--output", str(out_csv),
        "--clear",
    ])

    if exc_to_raise is not None:
        with pytest.raises(type(exc_to_raise)):
            run_campaign(args)
    else:
        run_campaign(args)

    assert len(simulator_init_kwargs) == 1
    assert simulator_init_kwargs[0]["carla_map"] == config.CARLA_MAP_NAME
    assert simulator_init_kwargs[0]["render"] is False
    assert simulator_init_kwargs[0]["timestep"] == pytest.approx(0.01)

    assert len(physx_calls) == 1
    assert physx_calls[0][0] is sim_world
    assert physx_calls[0][1] == pytest.approx(0.01)
    assert manager_worlds == [sim_world]

    assert call_order.index("simulator_init") < call_order.index("configure_world_physx")
    assert call_order.index("configure_world_physx") < call_order.index("manager_start")
    assert call_order.index("simulator_destroy") < call_order.index("pause_world_synchronous")
    assert call_order[-1] == "pause_world_synchronous"
    assert call_order.count("simulator_destroy") == 1
    assert pause_calls == [(sim_world, pytest.approx(0.01))]
    assert shutdown_calls == []


@pytest.mark.parametrize("abort_early", [False, True])
def test_run_campaign_shutdown_carla_flag_mock(tmp_path: Path, monkeypatch, abort_early: bool):
    call_order: list[str] = []
    pause_calls: list[tuple[object, float]] = []
    shutdown_calls: list[bool] = []

    sim_world = SimpleNamespace(
        tag="simulator_world",
        get_map=lambda: SimpleNamespace(name=f"/Game/Carla/Maps/{config.CARLA_MAP_NAME}"),
    )

    class _FakeClient:
        def __init__(self, host, port):
            pass

        def set_timeout(self, timeout):
            pass

        def get_world(self):
            return sim_world

    class _FakeCarlaSimulator:
        def __init__(self, **kwargs):
            self.world = sim_world

        def simulate(self, scene, maxSteps=None):
            if abort_early:
                raise KeyboardInterrupt("ctrl-c")

        def destroy(self):
            call_order.append("simulator_destroy")

    class _FakeScenario:
        def generate(self):
            return SimpleNamespace(params={"target_mass_kg": 1500.0}), 1

    class _FakeAutopilotManager:
        def __init__(self, client, world, subclass, driver_post_shock, dt, log_frames, target_mass):
            self.driver_post_shock = driver_post_shock
            self.shock_duration_sec = 1.0
            self.shock_duration_ticks = 100
            self.side_collision_frame = None
            self.barrier_collision_frame = None
            self.delta_v_ego = 0.0
            self.delta_v_target = 0.0
            self.effective_side_delta_v = 0.0
            self.sev_side_val = 0
            self.barrier_impact_type = ""
            self.barrier_impact_speed = 0.0
            self.sev_barrier_val = 0
            self.configured = True
            self.frame_buffer = []

        def start(self):
            pass

        def stop(self):
            pass

        def get_barrier_collision_actor(self):
            return "None"

        def compute_ditch_metrics(self):
            return (0, "None", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, "")

    fake_carla = ModuleType("carla")
    fake_carla.Client = _FakeClient
    fake_scenic = ModuleType("scenic")
    fake_scenic.scenarioFromFile = lambda path, params=None: _FakeScenario()
    fake_simulators = ModuleType("scenic.simulators")
    fake_scenic_carla = ModuleType("scenic.simulators.carla")
    fake_scenic_carla_sim = ModuleType("scenic.simulators.carla.simulator")
    fake_scenic_carla_sim.CarlaSimulator = _FakeCarlaSimulator

    monkeypatch.setitem(sys.modules, "carla", fake_carla)
    monkeypatch.setitem(sys.modules, "scenic", fake_scenic)
    monkeypatch.setitem(sys.modules, "scenic.simulators", fake_simulators)
    monkeypatch.setitem(sys.modules, "scenic.simulators.carla", fake_scenic_carla)
    monkeypatch.setitem(sys.modules, "scenic.simulators.carla.simulator", fake_scenic_carla_sim)

    monkeypatch.setattr(campaign_mod, "configure_world_physx", lambda w, dt: None)
    monkeypatch.setattr(
        campaign_mod,
        "pause_world_synchronous",
        lambda w, dt: (call_order.append("pause_world_synchronous"), pause_calls.append((w, dt))),
    )
    monkeypatch.setattr(
        campaign_mod,
        "shutdown_carla_server",
        lambda: (call_order.append("shutdown_carla_server"), shutdown_calls.append(True), True)[-1],
    )
    monkeypatch.setattr(campaign_mod, "AutopilotManager", _FakeAutopilotManager)
    monkeypatch.setattr(campaign_mod.time, "sleep", lambda _sec: None)

    args = build_arg_parser().parse_args([
        "--subclass", "B",
        "--runs", "1",
        "--timestep", "0.01",
        "--seed", "42",
        "--output", str(tmp_path / "shutdown_mock.csv"),
        "--clear",
        "--shutdown-carla",
    ])
    assert args.shutdown_carla is True

    if abort_early:
        with pytest.raises(KeyboardInterrupt):
            run_campaign(args)
        assert call_order == ["simulator_destroy", "pause_world_synchronous"]
        assert shutdown_calls == []
        assert pause_calls == [(sim_world, pytest.approx(0.01))]
    else:
        run_campaign(args)
        assert call_order == ["simulator_destroy", "shutdown_carla_server"]
        assert shutdown_calls == [True]
        assert pause_calls == []


def test_pause_world_synchronous_and_shutdown_carla_server_mock(monkeypatch):
    applied_settings = []

    class _MockWorld:
        def __init__(self):
            self._settings = SimpleNamespace(
                synchronous_mode=False,
                fixed_delta_seconds=None,
                no_rendering_mode=True,
            )

        def get_settings(self):
            return self._settings

        def apply_settings(self, s):
            applied_settings.append(s)

    world = _MockWorld()
    res = pause_world_synchronous(world, 0.01)
    assert len(applied_settings) == 1
    assert res.synchronous_mode is True
    assert res.fixed_delta_seconds == pytest.approx(0.01)
    assert res.no_rendering_mode is False

    # Проверяем shutdown_carla_server на Windows-ветке без реального убийства процессов
    commands: list[list[str]] = []

    def _fake_subprocess_run(cmd, **kwargs):
        commands.append(cmd)
        if cmd[0] == "taskkill" and "/F" not in cmd:
            # Допустим Shipping закрылся мягко, а лаунчер CarlaUE4.exe требует /F
            rc = 0 if "Shipping" in cmd[-1] else 1
            return SimpleNamespace(returncode=rc, stdout="", stderr="")
        if cmd[0] == "tasklist":
            # Shipping уже нет, CarlaUE4.exe ещё висит
            stdout = "CarlaUE4.exe   12080 Console" if "CarlaUE4.exe" in cmd[2] else "INFO: No tasks"
            return SimpleNamespace(returncode=0, stdout=stdout, stderr="")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(campaign_mod.sys, "platform", "win32")
    monkeypatch.setattr(campaign_mod.subprocess, "run", _fake_subprocess_run)
    monkeypatch.setattr(campaign_mod.time, "sleep", lambda _sec: None)

    assert shutdown_carla_server(graceful_wait_sec=0.0) is True
    assert ["taskkill", "/IM", "CarlaUE4-Win64-Shipping.exe"] in commands
    assert ["taskkill", "/IM", "CarlaUE4.exe"] in commands
    assert ["taskkill", "/F", "/T", "/IM", "CarlaUE4.exe"] in commands
    assert ["taskkill", "/F", "/T", "/IM", "CarlaUE4-Win64-Shipping.exe"] not in commands



