#!/usr/bin/env python

# Copyright (c) 2025 Computer Vision Center (CVC) at the Universitat Autonoma de
# Barcelona (UAB).
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
#
# Based on CARLA's manual_control.py example.

"""
CARLA Data Collector (Tesla Model 3, nuScenes-style front cameras)

차량을 직접 운전하면서 위치를 확인하고, R 키를 누르면 전방 3개 위치(FL/F/FR)의
RGB / Semantic Segmentation(CityScapes) / Cosmos Visualization 이미지를
동기 모드(10Hz)로 8초간 수집한 뒤 자동으로 수집 모드를 종료합니다.

    W / UP        : throttle
    S / DOWN      : brake
    A/D / L/R     : steer
    Q             : toggle reverse
    SPACE         : hand-brake
    P             : toggle autopilot  (수집 중 차량을 움직이려면 권장)
    M             : toggle manual transmission
    ,/.           : gear up/down

    TAB           : change display camera position
    C             : change weather (Shift+C reverse)

    R             : START data collection (8s @ 10Hz, then auto-stop)

    F1            : toggle HUD
    H/?           : toggle help
    ESC           : quit
"""

from __future__ import print_function


# ==============================================================================
# -- 사용자 설정 (여기에서 각 센서 데이터 취득 여부 / 파라미터 조정) -----------------
# ==============================================================================

# 각 센서 데이터를 취득할지 여부 (True/False)
COLLECT_RGB    = True    # RGB 이미지
COLLECT_SEG    = True   # Semantic Segmentation (CityScapes palette)
COLLECT_COSMOS = True   # Cosmos Visualization
COLLECT_DEPTH  = True    # Depth 이미지

# Depth 저장 방식:
#   'raw'  -> 실제 거리값이 RGB 채널에 인코딩됨 (나중에 미터 단위로 복원 가능, 데이터셋 권장)
#   'log'  -> 로그 그레이스케일 (가까운 거리 시각화에 유리)
#   'gray' -> 선형 그레이스케일
DEPTH_COLOR_MODE = 'log'

# 데이터 카메라 이미지 크기
IMAGE_WIDTH  = 960
IMAGE_HEIGHT = 720

# 카메라 수평 화각(도). nuScenes 전방 카메라와 유사하게 설정.
CAMERA_FOV = 70.0

# 데이터 취득 주기 / 시간
COLLECT_HZ       = 10      # Hz  (동기 모드 fixed_delta = 1/HZ)
COLLECT_DURATION = 8.0     # 초

# 차량 블루프린트 (ego vehicle)
EGO_VEHICLE_FILTER = 'vehicle.tesla.model3'

# 결과를 저장할 기준 폴더 (carlaData_n 폴더가 이 안에 생성됨)
OUTPUT_BASE_DIR = '.'

# 디스플레이(자차를 비추는) 윈도우 해상도
DISPLAY_RES = '1280x720'

# ------------------------------------------------------------------------------
# nuScenes 전방 3개 카메라와 유사한 장착 위치 / 방향 (차량 기준 좌표계)
#   CARLA 좌표계: x=전방, y=우측, z=상방, yaw(+)=우회전
#   -> FRONT_LEFT 는 yaw 음수(좌측), FRONT_RIGHT 는 yaw 양수(우측)
# ------------------------------------------------------------------------------
def _make_positions():
    import carla
    return [
        ('FL', carla.Transform(carla.Location(x=1.3, y=-0.5, z=1.5),
                               carla.Rotation(yaw=-55.0))),   # FRONT_LEFT
        ('F',  carla.Transform(carla.Location(x=1.5, y=0.0,  z=1.5),
                               carla.Rotation(yaw=0.0))),     # FRONT
        ('FR', carla.Transform(carla.Location(x=1.3, y=0.5,  z=1.5),
                               carla.Rotation(yaw=55.0))),    # FRONT_RIGHT
    ]


# ==============================================================================
# -- imports -------------------------------------------------------------------
# ==============================================================================

import carla
from carla import ColorConverter as cc

import argparse
import datetime
import logging
import math
import os
import re
import sys
import weakref
import collections

try:
    import queue
except ImportError:
    import Queue as queue  # py2

try:
    import pygame
    from pygame.locals import KMOD_CTRL
    from pygame.locals import KMOD_SHIFT
    from pygame.locals import K_BACKSPACE
    from pygame.locals import K_COMMA
    from pygame.locals import K_DOWN
    from pygame.locals import K_ESCAPE
    from pygame.locals import K_F1
    from pygame.locals import K_LEFT
    from pygame.locals import K_PERIOD
    from pygame.locals import K_RIGHT
    from pygame.locals import K_SLASH
    from pygame.locals import K_SPACE
    from pygame.locals import K_TAB
    from pygame.locals import K_UP
    from pygame.locals import K_a
    from pygame.locals import K_c
    from pygame.locals import K_d
    from pygame.locals import K_h
    from pygame.locals import K_m
    from pygame.locals import K_p
    from pygame.locals import K_q
    from pygame.locals import K_r
    from pygame.locals import K_s
    from pygame.locals import K_w
except ImportError:
    raise RuntimeError('cannot import pygame, make sure pygame package is installed')

try:
    import numpy as np
except ImportError:
    raise RuntimeError('cannot import numpy, make sure numpy package is installed')


# 취득할 (그룹명, 블루프린트, 컬러컨버터) 정의 -- 설정 플래그에 따라 구성
def build_sensor_groups():
    groups = []
    if COLLECT_RGB:
        groups.append(('rgbImage', 'sensor.camera.rgb', cc.Raw))
    if COLLECT_SEG:
        groups.append(('segImage', 'sensor.camera.semantic_segmentation', cc.CityScapesPalette))
    if COLLECT_COSMOS:
        groups.append(('cosmosVisImage', 'sensor.camera.cosmos_visualization', cc.Raw))
    if COLLECT_DEPTH:
        depth_conv = {'raw': cc.Raw,
                      'log': cc.LogarithmicDepth,
                      'gray': cc.Depth}.get(DEPTH_COLOR_MODE, cc.Raw)
        groups.append(('depthImage', 'sensor.camera.depth', depth_conv))
    return groups


# ==============================================================================
# -- Global functions ----------------------------------------------------------
# ==============================================================================


def find_weather_presets():
    rgx = re.compile('.+?(?:(?<=[a-z])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])|$)')
    name = lambda x: ' '.join(m.group(0) for m in rgx.finditer(x))
    presets = [x for x in dir(carla.WeatherParameters) if re.match('[A-Z].+', x)]
    return [(getattr(carla.WeatherParameters, x), name(x)) for x in presets]


def get_actor_display_name(actor, truncate=250):
    name = ' '.join(actor.type_id.replace('_', '.').title().split('.')[1:])
    return (name[:truncate - 1] + u'\u2026') if len(name) > truncate else name


def get_next_output_dir(base_dir):
    """base_dir 안의 carlaData_<n> 폴더들을 보고 (가장 큰 n)+1 번호로 새 폴더 생성."""
    existing = []
    if os.path.isdir(base_dir):
        for entry in os.listdir(base_dir):
            m = re.match(r'^carlaData_(\d+)$', entry)
            if m and os.path.isdir(os.path.join(base_dir, entry)):
                existing.append(int(m.group(1)))
    n = (max(existing) + 1) if existing else 1
    path = os.path.join(base_dir, 'carlaData_%d' % n)
    os.makedirs(path, exist_ok=True)
    return path


# ==============================================================================
# -- DataCollector -------------------------------------------------------------
# ==============================================================================


class DataCollector(object):
    """전방 3개 위치(FL/F/FR)에 RGB/SEG/Cosmos 센서를 스폰하고 동기적으로 저장."""

    def __init__(self, world, parent_actor):
        self.world = world
        self._parent = parent_actor
        self.sensors = []          # 각 항목: dict(group,pos,converter,sensor,queue,dir)
        self.collecting = False
        self.base_dir = None
        self._spawn_sensors()

    def _spawn_sensors(self):
        groups = build_sensor_groups()
        if not groups:
            print('  [DataCollector] 취득 가능한 센서가 하나도 활성화되어 있지 않습니다.')
            return

        bp_library = self.world.get_blueprint_library()
        positions = _make_positions()

        for group, bp_name, converter in groups:
            bp = bp_library.find(bp_name)
            if bp is None:
                print("  [DataCollector] 경고: 블루프린트 '%s' 를 찾을 수 없습니다. 건너뜁니다." % bp_name)
                continue
            if bp.has_attribute('image_size_x'):
                bp.set_attribute('image_size_x', str(IMAGE_WIDTH))
            if bp.has_attribute('image_size_y'):
                bp.set_attribute('image_size_y', str(IMAGE_HEIGHT))
            if bp.has_attribute('fov'):
                bp.set_attribute('fov', str(CAMERA_FOV))
            # 매 시뮬레이션 스텝마다 캡처 (동기 모드 + fixed_delta 로 주기 결정)
            if bp.has_attribute('sensor_tick'):
                bp.set_attribute('sensor_tick', '0.0')

            for pos, transform in positions:
                q = queue.Queue()
                sensor = self.world.spawn_actor(bp, transform, attach_to=self._parent)
                sensor.listen(q.put)
                self.sensors.append({
                    'group': group,
                    'pos': pos,
                    'converter': converter,
                    'sensor': sensor,
                    'queue': q,
                    'dir': None,
                })
        print('  [DataCollector] 데이터 센서 %d 개 스폰 완료.' % len(self.sensors))

    def drain(self):
        """일반 주행 중 큐가 무한히 쌓이지 않도록 비워줌."""
        for s in self.sensors:
            try:
                while True:
                    s['queue'].get_nowait()
            except queue.Empty:
                pass

    def start_collection(self):
        """수집용 폴더 구조 생성 + 큐 초기화 후 수집 모드 진입."""
        if not self.sensors:
            print('  [DataCollector] 활성화된 센서가 없어 수집을 시작할 수 없습니다.')
            return None
        self.base_dir = get_next_output_dir(OUTPUT_BASE_DIR)
        for s in self.sensors:
            sub = os.path.join(self.base_dir, s['group'], '%s_%s' % (s['group'], s['pos']))
            os.makedirs(sub, exist_ok=True)
            s['dir'] = sub
        self.drain()
        self.collecting = True
        print('  [DataCollector] 수집 시작 -> %s' % os.path.abspath(self.base_dir))
        return self.base_dir

    def save_frame(self, frame, idx, timeout=2.0):
        """현재 tick(frame)에 해당하는 이미지를 각 센서 큐에서 꺼내 저장."""
        for s in self.sensors:
            image = None
            while True:
                try:
                    data = s['queue'].get(timeout=timeout)
                except queue.Empty:
                    print('  [DataCollector] 경고: %s_%s 프레임 %d 수신 실패(timeout).'
                          % (s['group'], s['pos'], frame))
                    break
                if data.frame == frame:
                    image = data
                    break
                # 더 오래된 프레임은 버림
            if image is not None:
                path = os.path.join(s['dir'], '%06d.png' % idx)
                image.save_to_disk(path, s['converter'])

    def destroy(self):
        for s in self.sensors:
            if s['sensor'] is not None:
                try:
                    s['sensor'].stop()
                    s['sensor'].destroy()
                except Exception:
                    pass
        self.sensors = []


# ==============================================================================
# -- World ---------------------------------------------------------------------
# ==============================================================================


class World(object):
    def __init__(self, carla_world, hud, args):
        self.world = carla_world
        self.sync = args.sync
        self.actor_role_name = args.rolename
        try:
            self.map = self.world.get_map()
        except RuntimeError as error:
            print('RuntimeError: {}'.format(error))
            print('  The server could not send the OpenDRIVE (.xodr) file:')
            print('  Make sure it exists, has the same name of your town, and is correct.')
            sys.exit(1)
        self.hud = hud
        self.player = None
        self.collision_sensor = None
        self.gnss_sensor = None
        self.imu_sensor = None
        self.camera_manager = None
        self.data_collector = None
        self._weather_presets = find_weather_presets()
        self._weather_index = 0
        self._actor_filter = args.filter
        self._actor_generation = args.generation
        self._gamma = args.gamma
        self.restart()
        self.world.on_tick(hud.on_world_tick)

    def restart(self):
        # 디스플레이 카메라 설정 유지
        cam_pos_index = self.camera_manager.transform_index if self.camera_manager is not None else 0

        # Tesla Model 3 블루프린트 가져오기
        blueprint_list = self.world.get_blueprint_library().filter(self._actor_filter)
        if not blueprint_list:
            raise ValueError("Couldn't find any blueprints with filter '%s'" % self._actor_filter)
        blueprint = blueprint_list[0]
        blueprint.set_attribute('role_name', self.actor_role_name)
        if blueprint.has_attribute('color'):
            color = blueprint.get_attribute('color').recommended_values[0]
            blueprint.set_attribute('color', color)
        if blueprint.has_attribute('is_invincible'):
            blueprint.set_attribute('is_invincible', 'true')

        # 차량 스폰
        if self.player is not None:
            spawn_point = self.player.get_transform()
            spawn_point.location.z += 2.0
            spawn_point.rotation.roll = 0.0
            spawn_point.rotation.pitch = 0.0
            self.destroy()
            self.player = self.world.try_spawn_actor(blueprint, spawn_point)
            self.modify_vehicle_physics(self.player)
        while self.player is None:
            if not self.map.get_spawn_points():
                print('There are no spawn points available in your map/town.')
                sys.exit(1)
            spawn_points = self.map.get_spawn_points()
            import random
            spawn_point = random.choice(spawn_points)
            self.player = self.world.try_spawn_actor(blueprint, spawn_point)
            self.modify_vehicle_physics(self.player)

        # 센서 설정
        self.collision_sensor = CollisionSensor(self.player, self.hud)
        self.gnss_sensor = GnssSensor(self.player)
        self.imu_sensor = IMUSensor(self.player)
        self.camera_manager = CameraManager(self.player, self.hud, self._gamma)
        self.camera_manager.transform_index = cam_pos_index
        self.camera_manager.set_sensor()
        # 데이터 수집 센서 (R 누르기 전 미리 스폰)
        self.data_collector = DataCollector(self.world, self.player)

        actor_type = get_actor_display_name(self.player)
        self.hud.notification(actor_type)

        if self.sync:
            self.world.tick()
        else:
            self.world.wait_for_tick()

    def next_weather(self, reverse=False):
        self._weather_index += -1 if reverse else 1
        self._weather_index %= len(self._weather_presets)
        preset = self._weather_presets[self._weather_index]
        self.hud.notification('Weather: %s' % preset[1])
        self.player.get_world().set_weather(preset[0])

    def modify_vehicle_physics(self, actor):
        try:
            physics_control = actor.get_physics_control()
            physics_control.use_sweep_wheel_collision = True
            actor.apply_physics_control(physics_control)
        except Exception:
            pass

    def tick(self, clock):
        self.hud.tick(self, clock)

    def render(self, display):
        self.camera_manager.render(display)
        self.hud.render(display)

    def destroy(self):
        if self.data_collector is not None:
            self.data_collector.destroy()
            self.data_collector = None
        sensors = [
            self.camera_manager.sensor if self.camera_manager else None,
            self.collision_sensor.sensor if self.collision_sensor else None,
            self.gnss_sensor.sensor if self.gnss_sensor else None,
            self.imu_sensor.sensor if self.imu_sensor else None]
        for sensor in sensors:
            if sensor is not None:
                sensor.stop()
                sensor.destroy()
        if self.player is not None:
            self.player.destroy()


# ==============================================================================
# -- KeyboardControl -----------------------------------------------------------
# ==============================================================================


class KeyboardControl(object):
    """키보드 입력 처리."""

    def __init__(self, world, start_in_autopilot):
        self._autopilot_enabled = start_in_autopilot
        self.start_collection = False
        if isinstance(world.player, carla.Vehicle):
            self._control = carla.VehicleControl()
            world.player.set_autopilot(self._autopilot_enabled)
        else:
            raise NotImplementedError("This collector only supports vehicles.")
        self._steer_cache = 0.0
        world.hud.notification("Press 'H' or '?' for help.  Press 'R' to collect data.", seconds=6.0)

    def parse_events(self, client, world, clock, sync_mode):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return True
            elif event.type == pygame.KEYUP:
                if self._is_quit_shortcut(event.key):
                    return True
                elif event.key == K_BACKSPACE:
                    if self._autopilot_enabled:
                        world.player.set_autopilot(False)
                        world.restart()
                        world.player.set_autopilot(True)
                    else:
                        world.restart()
                elif event.key == K_F1:
                    world.hud.toggle_info()
                elif event.key == K_h or (event.key == K_SLASH and pygame.key.get_mods() & KMOD_SHIFT):
                    world.hud.help.toggle()
                elif event.key == K_TAB:
                    world.camera_manager.toggle_camera()
                elif event.key == K_c and pygame.key.get_mods() & KMOD_SHIFT:
                    world.next_weather(reverse=True)
                elif event.key == K_c:
                    world.next_weather()
                elif event.key == K_r:
                    # 데이터 수집 시작 요청 (game_loop 에서 처리)
                    self.start_collection = True
                elif event.key == K_q:
                    self._control.gear = 1 if self._control.reverse else -1
                elif event.key == K_m:
                    self._control.manual_gear_shift = not self._control.manual_gear_shift
                    self._control.gear = world.player.get_control().gear
                    world.hud.notification('%s Transmission' %
                                           ('Manual' if self._control.manual_gear_shift else 'Automatic'))
                elif self._control.manual_gear_shift and event.key == K_COMMA:
                    self._control.gear = max(-1, self._control.gear - 1)
                elif self._control.manual_gear_shift and event.key == K_PERIOD:
                    self._control.gear = self._control.gear + 1
                elif event.key == K_p and not pygame.key.get_mods() & KMOD_CTRL:
                    if not self._autopilot_enabled and not sync_mode:
                        print("WARNING: asynchronous mode + traffic may have issues.")
                    self._autopilot_enabled = not self._autopilot_enabled
                    world.player.set_autopilot(self._autopilot_enabled)
                    world.hud.notification(
                        'Autopilot %s' % ('On' if self._autopilot_enabled else 'Off'))

        if not self._autopilot_enabled:
            self._parse_vehicle_keys(pygame.key.get_pressed(), clock.get_time())
            self._control.reverse = self._control.gear < 0
            world.player.apply_control(self._control)

    def _parse_vehicle_keys(self, keys, milliseconds):
        if keys[K_UP] or keys[K_w]:
            self._control.throttle = min(self._control.throttle + 0.1, 1.00)
        else:
            self._control.throttle = 0.0

        if keys[K_DOWN] or keys[K_s]:
            self._control.brake = min(self._control.brake + 0.2, 1)
        else:
            self._control.brake = 0

        steer_increment = 5e-4 * milliseconds
        if keys[K_LEFT] or keys[K_a]:
            if self._steer_cache > 0:
                self._steer_cache = 0
            else:
                self._steer_cache -= steer_increment
        elif keys[K_RIGHT] or keys[K_d]:
            if self._steer_cache < 0:
                self._steer_cache = 0
            else:
                self._steer_cache += steer_increment
        else:
            self._steer_cache = 0.0
        self._steer_cache = min(0.7, max(-0.7, self._steer_cache))
        self._control.steer = round(self._steer_cache, 1)
        self._control.hand_brake = keys[K_SPACE]

    @staticmethod
    def _is_quit_shortcut(key):
        return (key == K_ESCAPE) or (key == K_q and pygame.key.get_mods() & KMOD_CTRL)


# ==============================================================================
# -- HUD -----------------------------------------------------------------------
# ==============================================================================


class HUD(object):
    def __init__(self, width, height):
        self.dim = (width, height)
        font = pygame.font.Font(pygame.font.get_default_font(), 20)
        font_name = 'courier' if os.name == 'nt' else 'mono'
        fonts = [x for x in pygame.font.get_fonts() if font_name in x]
        default_font = 'ubuntumono'
        mono = default_font if default_font in fonts else fonts[0]
        mono = pygame.font.match_font(mono)
        self._font_mono = pygame.font.Font(mono, 12 if os.name == 'nt' else 14)
        self._notifications = FadingText(font, (width, 40), (0, height - 40))
        self.help = HelpText(pygame.font.Font(mono, 16), width, height)
        self.server_fps = 0
        self.frame = 0
        self.simulation_time = 0
        self._show_info = True
        self._info_text = []
        self._server_clock = pygame.time.Clock()

    def on_world_tick(self, world_snapshot):
        self._server_clock.tick()
        self.server_fps = self._server_clock.get_fps()
        self.frame = world_snapshot.frame
        self.simulation_time = world_snapshot.elapsed_seconds

    def tick(self, world, clock):
        self._notifications.tick(world, clock)
        if not self._show_info:
            return
        t = world.player.get_transform()
        v = world.player.get_velocity()
        c = world.player.get_control()
        compass = world.imu_sensor.compass
        heading = 'N' if compass > 270.5 or compass < 89.5 else ''
        heading += 'S' if 90.5 < compass < 269.5 else ''
        heading += 'E' if 0.5 < compass < 179.5 else ''
        heading += 'W' if 180.5 < compass < 359.5 else ''
        colhist = world.collision_sensor.get_collision_history()
        collision = [colhist[x + self.frame - 200] for x in range(0, 200)]
        max_col = max(1.0, max(collision))
        collision = [x / max_col for x in collision]
        vehicles = world.world.get_actors().filter('vehicle.*')
        self._info_text = [
            'Server:  % 16.0f FPS' % self.server_fps,
            'Client:  % 16.0f FPS' % clock.get_fps(),
            '',
            'Vehicle: % 20s' % get_actor_display_name(world.player, truncate=20),
            'Map:     % 20s' % world.map.name.split('/')[-1],
            'Simulation time: % 12s' % datetime.timedelta(seconds=int(self.simulation_time)),
            '',
            'Speed:   % 15.0f km/h' % (3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2)),
            u'Compass:% 17.0f\N{DEGREE SIGN} % 2s' % (compass, heading),
            'Accelero: (%5.1f,%5.1f,%5.1f)' % (world.imu_sensor.accelerometer),
            'Gyroscop: (%5.1f,%5.1f,%5.1f)' % (world.imu_sensor.gyroscope),
            'Location:% 20s' % ('(% 5.1f, % 5.1f)' % (t.location.x, t.location.y)),
            'GNSS:% 24s' % ('(% 2.6f, % 3.6f)' % (world.gnss_sensor.lat, world.gnss_sensor.lon)),
            'Height:  % 18.0f m' % t.location.z,
            '']
        if isinstance(c, carla.VehicleControl):
            self._info_text += [
                ('Throttle:', c.throttle, 0.0, 1.0),
                ('Steer:', c.steer, -1.0, 1.0),
                ('Brake:', c.brake, 0.0, 1.0),
                ('Reverse:', c.reverse),
                ('Hand brake:', c.hand_brake),
                ('Manual:', c.manual_gear_shift),
                'Gear:        %s' % {-1: 'R', 0: 'N'}.get(c.gear, c.gear)]
        self._info_text += [
            '',
            'Collision:',
            collision,
            '',
            'Number of vehicles: % 8d' % len(vehicles)]

    def toggle_info(self):
        self._show_info = not self._show_info

    def notification(self, text, seconds=2.0):
        self._notifications.set_text(text, seconds=seconds)

    def error(self, text):
        self._notifications.set_text('Error: %s' % text, (255, 0, 0))

    def render(self, display):
        if self._show_info:
            info_surface = pygame.Surface((220, self.dim[1]))
            info_surface.set_alpha(100)
            display.blit(info_surface, (0, 0))
            v_offset = 4
            bar_h_offset = 100
            bar_width = 106
            for item in self._info_text:
                if v_offset + 18 > self.dim[1]:
                    break   
                if isinstance(item, list):
                    if len(item) > 1:
                        points = [(x + 8, v_offset + 8 + (1.0 - y) * 30) for x, y in enumerate(item)]
                        pygame.draw.lines(display, (255, 136, 0), False, points, 2)
                    item = None
                    v_offset += 18
                elif isinstance(item, tuple):
                    if isinstance(item[1], bool):
                        rect = pygame.Rect((bar_h_offset, v_offset + 8), (6, 6))
                        pygame.draw.rect(display, (255, 255, 255), rect, 0 if item[1] else 1)
                    else:
                        rect_border = pygame.Rect((bar_h_offset, v_offset + 8), (bar_width, 6))
                        pygame.draw.rect(display, (255, 255, 255), rect_border, 1)
                        f = (item[1] - item[2]) / (item[3] - item[2])
                        if item[2] < 0.0:
                            rect = pygame.Rect((bar_h_offset + f * (bar_width - 6), v_offset + 8), (6, 6))
                        else:
                            rect = pygame.Rect((bar_h_offset, v_offset + 8), (f * bar_width, 6))
                        pygame.draw.rect(display, (255, 255, 255), rect)
                    item = item[0]
                if item:
                    surface = self._font_mono.render(item, True, (255, 255, 255))
                    display.blit(surface, (8, v_offset))
                v_offset += 18
        self._notifications.render(display)
        self.help.render(display)


# ==============================================================================
# -- FadingText ----------------------------------------------------------------
# ==============================================================================


class FadingText(object):
    def __init__(self, font, dim, pos):
        self.font = font
        self.dim = dim
        self.pos = pos
        self.seconds_left = 0
        self.surface = pygame.Surface(self.dim)

    def set_text(self, text, color=(255, 255, 255), seconds=2.0):
        text_texture = self.font.render(text, True, color)
        self.surface = pygame.Surface(self.dim)
        self.seconds_left = seconds
        self.surface.fill((0, 0, 0, 0))
        self.surface.blit(text_texture, (10, 11))

    def tick(self, _, clock):
        delta_seconds = 1e-3 * clock.get_time()
        self.seconds_left = max(0.0, self.seconds_left - delta_seconds)
        self.surface.set_alpha(500.0 * self.seconds_left)

    def render(self, display):
        display.blit(self.surface, self.pos)


# ==============================================================================
# -- HelpText ------------------------------------------------------------------
# ==============================================================================


class HelpText(object):
    def __init__(self, font, width, height):
        lines = __doc__.split('\n')
        self.font = font
        self.line_space = 18
        self.dim = (780, len(lines) * self.line_space + 12)
        self.pos = (0.5 * width - 0.5 * self.dim[0], 0.5 * height - 0.5 * self.dim[1])
        self.seconds_left = 0
        self.surface = pygame.Surface(self.dim)
        self.surface.fill((0, 0, 0, 0))
        for n, line in enumerate(lines):
            text_texture = self.font.render(line, True, (255, 255, 255))
            self.surface.blit(text_texture, (22, n * self.line_space))
            self._render = False
        self.surface.set_alpha(220)

    def toggle(self):
        self._render = not self._render

    def render(self, display):
        if self._render:
            display.blit(self.surface, self.pos)


# ==============================================================================
# -- CollisionSensor -----------------------------------------------------------
# ==============================================================================


class CollisionSensor(object):
    def __init__(self, parent_actor, hud):
        self.sensor = None
        self.history = []
        self._parent = parent_actor
        self.hud = hud
        world = self._parent.get_world()
        bp = world.get_blueprint_library().find('sensor.other.collision')
        self.sensor = world.spawn_actor(bp, carla.Transform(), attach_to=self._parent)
        weak_self = weakref.ref(self)
        self.sensor.listen(lambda event: CollisionSensor._on_collision(weak_self, event))

    def get_collision_history(self):
        history = collections.defaultdict(int)
        for frame, intensity in self.history:
            history[frame] += intensity
        return history

    @staticmethod
    def _on_collision(weak_self, event):
        self = weak_self()
        if not self:
            return
        actor_type = get_actor_display_name(event.other_actor)
        self.hud.notification('Collision with %r' % actor_type)
        impulse = event.normal_impulse
        intensity = math.sqrt(impulse.x**2 + impulse.y**2 + impulse.z**2)
        self.history.append((event.frame, intensity))
        if len(self.history) > 4000:
            self.history.pop(0)


# ==============================================================================
# -- GnssSensor ----------------------------------------------------------------
# ==============================================================================


class GnssSensor(object):
    def __init__(self, parent_actor):
        self.sensor = None
        self._parent = parent_actor
        self.lat = 0.0
        self.lon = 0.0
        world = self._parent.get_world()
        bp = world.get_blueprint_library().find('sensor.other.gnss')
        self.sensor = world.spawn_actor(bp, carla.Transform(carla.Location(x=1.0, z=2.8)), attach_to=self._parent)
        weak_self = weakref.ref(self)
        self.sensor.listen(lambda event: GnssSensor._on_gnss_event(weak_self, event))

    @staticmethod
    def _on_gnss_event(weak_self, event):
        self = weak_self()
        if not self:
            return
        self.lat = event.latitude
        self.lon = event.longitude


# ==============================================================================
# -- IMUSensor -----------------------------------------------------------------
# ==============================================================================


class IMUSensor(object):
    def __init__(self, parent_actor):
        self.sensor = None
        self._parent = parent_actor
        self.accelerometer = (0.0, 0.0, 0.0)
        self.gyroscope = (0.0, 0.0, 0.0)
        self.compass = 0.0
        world = self._parent.get_world()
        bp = world.get_blueprint_library().find('sensor.other.imu')
        self.sensor = world.spawn_actor(bp, carla.Transform(), attach_to=self._parent)
        weak_self = weakref.ref(self)
        self.sensor.listen(lambda sensor_data: IMUSensor._IMU_callback(weak_self, sensor_data))

    @staticmethod
    def _IMU_callback(weak_self, sensor_data):
        self = weak_self()
        if not self:
            return
        limits = (-99.9, 99.9)
        self.accelerometer = (
            max(limits[0], min(limits[1], sensor_data.accelerometer.x)),
            max(limits[0], min(limits[1], sensor_data.accelerometer.y)),
            max(limits[0], min(limits[1], sensor_data.accelerometer.z)))
        self.gyroscope = (
            max(limits[0], min(limits[1], math.degrees(sensor_data.gyroscope.x))),
            max(limits[0], min(limits[1], math.degrees(sensor_data.gyroscope.y))),
            max(limits[0], min(limits[1], math.degrees(sensor_data.gyroscope.z))))
        self.compass = math.degrees(sensor_data.compass)


# ==============================================================================
# -- CameraManager (디스플레이용 자차 추적 카메라) -------------------------------
# ==============================================================================


class CameraManager(object):
    def __init__(self, parent_actor, hud, gamma_correction):
        self.sensor = None
        self.surface = None
        self._parent = parent_actor
        self.hud = hud
        bound_x = 0.5 + self._parent.bounding_box.extent.x
        bound_z = 0.5 + self._parent.bounding_box.extent.z
        Attachment = carla.AttachmentType
        self._camera_transforms = [
            (carla.Transform(carla.Location(x=-2.0 * bound_x, y=0.0, z=2.0 * bound_z),
                             carla.Rotation(pitch=8.0)), Attachment.SpringArmGhost),   # 3인칭 (자차 보임)
            (carla.Transform(carla.Location(x=+0.8 * bound_x, y=0.0, z=1.3 * bound_z)),
             Attachment.Rigid),                                                        # 본넷
            (carla.Transform(carla.Location(x=-2.8 * bound_x, y=0.0, z=4.6 * bound_z),
                             carla.Rotation(pitch=6.0)), Attachment.SpringArmGhost),   # 상공
        ]
        self.transform_index = 0
        bp = self._parent.get_world().get_blueprint_library().find('sensor.camera.rgb')
        bp.set_attribute('image_size_x', str(hud.dim[0]))
        bp.set_attribute('image_size_y', str(hud.dim[1]))
        if bp.has_attribute('gamma'):
            bp.set_attribute('gamma', str(gamma_correction))
        self._bp = bp

    def set_sensor(self):
        if self.sensor is not None:
            self.sensor.destroy()
            self.surface = None
        self.sensor = self._parent.get_world().spawn_actor(
            self._bp,
            self._camera_transforms[self.transform_index][0],
            attach_to=self._parent,
            attachment_type=self._camera_transforms[self.transform_index][1])
        weak_self = weakref.ref(self)
        self.sensor.listen(lambda image: CameraManager._parse_image(weak_self, image))

    def toggle_camera(self):
        self.transform_index = (self.transform_index + 1) % len(self._camera_transforms)
        self.set_sensor()

    def render(self, display):
        if self.surface is not None:
            display.blit(self.surface, (0, 0))

    @staticmethod
    def _parse_image(weak_self, image):
        self = weak_self()
        if not self:
            return
        image.convert(cc.Raw)
        array = np.frombuffer(image.raw_data, dtype=np.dtype("uint8"))
        array = np.reshape(array, (image.height, image.width, 4))
        array = array[:, :, :3]
        array = array[:, :, ::-1]
        self.surface = pygame.surfarray.make_surface(array.swapaxes(0, 1))


# ==============================================================================
# -- game_loop() ---------------------------------------------------------------
# ==============================================================================


def game_loop(args):
    pygame.init()
    pygame.font.init()
    world = None
    original_settings = None

    total_frames = int(round(COLLECT_DURATION * COLLECT_HZ))
    fixed_delta = 1.0 / float(COLLECT_HZ)

    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(20.0)

        sim_world = client.get_world()

        # 동기 모드 강제 활성화 (멀티 카메라 싱크 보장)
        original_settings = sim_world.get_settings()
        settings = sim_world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = fixed_delta
        sim_world.apply_settings(settings)

        traffic_manager = client.get_trafficmanager()
        traffic_manager.set_synchronous_mode(True)
        args.sync = True

        display = pygame.display.set_mode(
            (args.width, args.height),
            pygame.HWSURFACE | pygame.DOUBLEBUF)
        display.fill((0, 0, 0))
        pygame.display.flip()

        hud = HUD(args.width, args.height)
        world = World(sim_world, hud, args)
        controller = KeyboardControl(world, args.autopilot)

        sim_world.tick()

        clock = pygame.time.Clock()

        # 수집 상태
        collecting = False
        collect_idx = 0

        while True:
            if not collecting:
                clock.tick_busy_loop(COLLECT_HZ)   # 일반 주행: 실시간 (10fps)
            else:
                clock.tick_busy_loop(1000)          # 수집 중: 최대한 빠르게

            frame = sim_world.tick()

            # 이벤트 / 컨트롤
            if controller.parse_events(client, world, clock, args.sync):
                return

            # R 키로 수집 시작 요청 처리
            if controller.start_collection:
                controller.start_collection = False
                if not collecting:
                    base = world.data_collector.start_collection()
                    if base is not None:
                        collecting = True
                        collect_idx = 0
                        hud.notification('Collecting data... (%d frames)' % total_frames, seconds=2.0)

            # 데이터 센서 큐 처리
            if collecting:
                world.data_collector.save_frame(frame, collect_idx)
                collect_idx += 1
                if collect_idx % 10 == 0:
                    print('  ... %d / %d frames' % (collect_idx, total_frames))
                if collect_idx >= total_frames:
                    collecting = False
                    world.data_collector.collecting = False
                    done_dir = os.path.abspath(world.data_collector.base_dir)
                    hud.notification('Collection finished -> %s' % done_dir, seconds=5.0)
                    print('  [DataCollector] 수집 완료 -> %s' % done_dir)
            else:
                world.data_collector.drain()

            world.tick(clock)
            world.render(display)

            # 수집 중에는 진행 상황을 화면에 표시
            if collecting:
                _draw_progress(display, hud, collect_idx, total_frames)

            pygame.display.flip()

    finally:
        if original_settings is not None:
            sim_world.apply_settings(original_settings)
            try:
                tm = client.get_trafficmanager()
                tm.set_synchronous_mode(False)
            except Exception:
                pass

        if world is not None:
            world.destroy()

        pygame.quit()


def _draw_progress(display, hud, idx, total):
    font = hud._font_mono
    msg = 'COLLECTING  %d / %d' % (idx, total)
    surface = font.render(msg, True, (255, 80, 80))
    display.blit(surface, (hud.dim[0] // 2 - 60, 20))


# ==============================================================================
# -- main() --------------------------------------------------------------------
# ==============================================================================


def main():
    argparser = argparse.ArgumentParser(description='CARLA Data Collector')
    argparser.add_argument('-v', '--verbose', action='store_true', dest='debug',
                           help='print debug information')
    argparser.add_argument('--host', metavar='H', default='127.0.0.1',
                           help='IP of the host server (default: 127.0.0.1)')
    argparser.add_argument('-p', '--port', metavar='P', default=2000, type=int,
                           help='TCP port to listen to (default: 2000)')
    argparser.add_argument('-a', '--autopilot', action='store_true',
                           help='enable autopilot (수집 중 차량을 움직이려면 권장)')
    argparser.add_argument('--res', metavar='WIDTHxHEIGHT', default=DISPLAY_RES,
                           help='window resolution (default: %s)' % DISPLAY_RES)
    argparser.add_argument('--filter', metavar='PATTERN', default=EGO_VEHICLE_FILTER,
                           help='actor filter (default: "%s")' % EGO_VEHICLE_FILTER)
    argparser.add_argument('--generation', metavar='G', default='All',
                           help='restrict to certain actor generation (default: "All")')
    argparser.add_argument('--rolename', metavar='NAME', default='hero',
                           help='actor role name (default: "hero")')
    argparser.add_argument('--gamma', default=2.2, type=float,
                           help='Gamma correction of the camera (default: 2.2)')
    argparser.add_argument('--sync', action='store_true',
                           help='(무시됨 - 동기 모드는 항상 강제 활성화됩니다)')
    args = argparser.parse_args()

    args.width, args.height = [int(x) for x in args.res.split('x')]

    log_level = logging.DEBUG if args.debug else logging.INFO
    logging.basicConfig(format='%(levelname)s: %(message)s', level=log_level)
    logging.info('listening to server %s:%s', args.host, args.port)

    print(__doc__)

    try:
        game_loop(args)
    except KeyboardInterrupt:
        print('\nCancelled by user. Bye!')


if __name__ == '__main__':
    main()