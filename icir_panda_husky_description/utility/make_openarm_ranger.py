#!/usr/bin/env python3
"""OpenArm 2.0 (양팔) + AgileX Ranger Mini 3.0 모델을 upstream 에서 굽는다.

만드는 것 (robots/ 아래):
  openarm_ranger.xml        MuJoCo 로봇. mujoco_simulation_phri_openarm_ranger.xml 이 include 한다.
  openarm_ranger.urdf       pinocchio 용 (컨트롤러가 읽는다). MJCF 를 컴파일한 값에서 뽑으므로 두 모델의
                            관절 축/링크 길이/질량이 어긋날 수 없다.
  openarm_ranger_rviz.urdf  robot_state_publisher 용 (가상 평면 관절 없음, 메시 없음).
그리고 meshes/openarm/ 로 필요한 메시를 복사한다.

    python3 make_openarm_ranger.py <openarm_mujoco 클론>

Ranger Mini 3.0 (4륜 조향+구동):
  pinocchio 는 Ranger 를 평면 3자유도 전방향 베이스로 본다: 바퀴 관절 대신 몸체 속도 관절
  drive_base_x/y/yaw (질량 거의 0)를 둔다. RobotWrapper 가 이 이름을 보고 S 를 전방향으로 만든다
  (구동 입력 = 몸체 [vx, vy, w]). 조향각/바퀴 속도는 phri_simul 의 swerve 변환이 만든다.
  MuJoCo 는 조향 4(위치 구동기) + 바퀴 4(속도 구동기)를 그대로 가진다.

upstream:
  https://github.com/enactic/openarm_mujoco   v2/   (36ce7ab, 2026-11-24, Apache-2.0)
  https://github.com/agilexrobotics/ugv_gazebo_sim  ranger_mini/ranger_mini_v3_gazebo/xacro/ranger_mini.urdf (49e93b4)
  Ranger 는 URDF 에서 치수(조향 축 자리, 바퀴 반지름/높이, 몸통 상자)와 질량을 쓴다. 겉모습은 공식 메시(dae)를
  utility/dae_to_stl.py 로 STL 로 바꿔 둔 meshes/ranger/ 를 쓰고, 충돌은 상자/원기둥이다.
  (2026-12-05 까지 Tracer 2.0 판도 있었다 - git 기록 참고)

판다 허스키 씬과 같게 맞춘 것 (컨트롤러/플러그인이 이름과 순서로 읽는다):
  - qpos 순서: 자유 관절(root) -> 조향/바퀴 8 -> 왼팔 7축 -> 왼 패드 관절 26 -> 오른팔 7축 -> 패드 관절.
    pinocchio 는 형제 관절을 이름순으로 번호 매겨 [x, y, yaw, 몸체 속도 3, 왼팔7, 오른팔7] 이 된다.
    오른팔이 맨 끝(tail(7))이라 판다 경로의 오른팔(촉진 팔) 코드가 그대로 맞는다.
  - 구동기 순서: 조향 4 -> 바퀴 4 -> 오른팔 7축 -> 왼팔 7축.
  - 촉진 패드/센서는 husky_panda_hand.xml 의 MASSAGE_PROBE 를 그대로 가져온다.
    판다 플랜지와 같은 방향의 도구 프레임(tool_frame, z 가 도구축)에 붙이므로 패드 상수
    (kPadLongLink7, kWristCamFromTip, kPadTiltDeg)가 그대로 맞는다. pinocchio 의 openarm_*_joint7
    프레임도 이 도구 프레임과 같게 돌려 둔다.
"""
import copy
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
ROBOTS = os.path.join(PKG, 'robots')
MESHES = os.path.join(PKG, 'meshes')

COLUMN_MASS = 4.0        # OpenArm 기둥/받침판/가슴 덮개 (upstream 받침대는 고정이라 질량이 없다)
# 기둥 받침판을 상판 앞쪽에 둔다. 팔(어깨~손목 0.44m)이 판다보다 짧아 앞으로 내민다.
# 받침판은 기둥 기준 x -0.155~0.095 라 0.20 이면 상판(x 0.36)을 안 넘는다.
COLUMN_X = 0.20
SHOULDER_Z = 0.697       # upstream 받침대: 팔 부착면 높이
# 도구 프레임 -> 프로브 대 시작점. 그리퍼 손가락을 떼고 그 축(ee z -0.068) 조금 앞, 하우징 면에 대를 붙인다.
PROBE_MOUNT = 0.070
# 패드 머리 꺾임 [deg] (판다 50도와 같은 축, 면 법선이 패드 긴 축 "위" 쪽으로 젖혀진다). 0 이면 곧은 패드.
# 5도 (2026-11-25): 15도로 런치하자 말림(-9~-13도)이 IK 로 안 풀렸다 - 오프라인 연구가 T 시작 높이를 5cm 낮게 넣은 실수였다.
# 제어기 좌표 높이로 다시 풀면 짐벌 13도 + 쓸기 경로 점검 탐색에서 0도와 5도가 6/6, 5도는 과신전 25도까지 풀린다(말림 -13 은 짐벌 끝).
PAD_TILT_DEG = 5.0
# --- Ranger Mini 3.0 (ranger_mini_v3_gazebo/xacro/ranger_mini.urdf, base_link 기준) ---------------
# 조향 축 (+-0.247, +-0.193, -0.1), 바퀴 중심은 그 0.12 아래, 바퀴 반지름 0.1 -> 바닥 z -0.32.
# 몸통 충돌 상자 0.72 x 0.5 x 0.225, 중심 z -0.0875 -> 상판 z 0.025 (바닥 위 0.345 = 사양 높이 345mm).
R_STEER = [('fl', 0.247, 0.193), ('fr', 0.247, -0.193), ('rl', -0.247, 0.193), ('rr', -0.247, -0.193)]
R_STEER_Z = -0.1
R_WHEEL_DROP = 0.12
R_WHEEL_R = 0.1
R_DECK_Z = 0.025
# 58kg 는 AgileX URDF 값. ⚠ 판매처 사양은 63/75/120kg 로 엇갈린다 - 실물을 재면 바꾼다.
R_MASS = 58.0
R_STEER_MASS, R_WHEEL_MASS = 1.0, 4.0
R_STEER_RANGE = 2.1     # [rad] URDF 조향 한계
# 기둥 아래 받침(상판 위). 랫풀다운 견갑 사이(spine3)가 받침 없이는 어깨 높이와 같아, 패드를 등에 대려면 손목이 어깨 위로
# 가야 하는데 OpenArm 팔꿈치는 한쪽으로만 접혀 그 자세가 없다. 기둥 바닥을 바닥 위 0.3705m 에 둔다(어깨 바닥 위 약 1.07m) -
# 처음 이식한 Tracer 2.0 (상판 0.1705 + 받침 0.20)에서 도달 탐색·촉진 상수를 맞춘 높이를 그대로 지킨다.
# ⚠ 실물 장착 높이는 정해지지 않았다 - 모바일을 직접 만들 때 이 값을 기준으로 본다.
R_RISER = 0.3705 - (-(R_STEER_Z - R_WHEEL_DROP) + R_WHEEL_R + R_DECK_Z)   # 0.0255
# 시작 자리: 판다 허스키와 같은 x=-1.2. 바퀴가 바닥(z -0.25)에 닿는 높이.
R_START = (-1.2, 0.0, -0.25 + (-(R_STEER_Z - R_WHEEL_DROP) + R_WHEEL_R))
# 구동기: 실물은 CAN 으로 몸체 속도만 받고 조향/바퀴는 드라이버가 돈다. 시뮬은 조향 위치 + 바퀴 속도 서보로 흉내 낸다.
# ⚠ 게인/토크 한계는 사양에 없다 - 바퀴 0.02초 시상수, 조향 약 0.1초에 맞춘 내 값.
R_WHEEL_KV, R_WHEEL_TMAX = 10.0, 15.0
R_STEER_KP, R_STEER_TMAX = 100.0, 10.0

N_LEFT_PAD_JOINTS = 26   # 짐벌 2 + 칸 24 (panda_husky_hqp.cpp / phri_simul.cpp 의 n_left_pad_ 와 같아야 한다)
NAME = 'openarm_ranger'
ZED_RAISE_DEG = 57.0     # 머리 ZED 마운트를 드는 각 (공식 62도 아래 -> 5도 아래)


def fmt(v):
    return ' '.join('%.6g' % x for x in v)


def load(path):
    return ET.parse(path).getroot()


def strip_fingers(arm_body, keep_geoms):
    """손가락 몸을 뗀다. keep_geoms 면 관절만 빼고 몸은 ee 에 붙여 둔다(왼팔 겉모습)."""
    for ee in arm_body.iter('body'):
        for f in [b for b in ee.findall('body') if 'finger' in b.get('name', '')]:
            if keep_geoms:
                for j in f.findall('joint'):
                    f.remove(j)
            else:
                ee.remove(f)


# 겉모습: AgileX 공식 메시(dae)를 STL 로 바꿔 둔 것(meshes/ranger/SOURCE.txt). MuJoCo 는 dae 를 못 읽는다.
# 몸통은 재질 색별로 나눴다(흰 몸체 - MuJoCo STL 20만 면 한계로 둘로 쪼갬, 짙은 회색, 검정, 밝은 회색). 면을 줄이면 얇은 판과 바퀴 트레드가 깨져 원본 그대로다. 충돌은 상자/타원체 그대로다.
R_BASE_PARTS = [('body1', '0.92 0.92 0.92 1'), ('body2', '0.92 0.92 0.92 1'), ('dark', '0.18 0.18 0.18 1'), ('black', '0.05 0.05 0.05 1'), ('gray', '0.7 0.7 0.7 1')]


def ranger_body(wb, asset):
    for part, _ in R_BASE_PARTS:
        ET.SubElement(asset, 'mesh', name='ranger_base_%s' % part, file='ranger/base_%s.stl' % part)
    ET.SubElement(asset, 'mesh', name='ranger_steer', file='ranger/steer.stl')
    ET.SubElement(asset, 'mesh', name='ranger_wheel', file='ranger/wheel.stl')
    rb = ET.SubElement(wb, 'body', name='ranger', pos=fmt(R_START))
    ET.SubElement(rb, 'freejoint', name='root')
    lx, ly, lz = 0.72, 0.5, 0.225
    ET.SubElement(rb, 'inertial', pos='0 0 0', mass='%g' % R_MASS,
                  diaginertia=fmt([R_MASS / 12 * (ly**2 + lz**2), R_MASS / 12 * (lx**2 + lz**2), R_MASS / 12 * (lx**2 + ly**2)]))
    for part, rgba in R_BASE_PARTS:
        ET.SubElement(rb, 'geom', type='mesh', mesh='ranger_base_%s' % part, rgba=rgba, contype='0', conaffinity='0', group='1')
    ET.SubElement(rb, 'geom', name='ranger_body', type='box', size=fmt([lx / 2, ly / 2, lz / 2]), pos='0 0 -0.0875',
                  rgba='0.15 0.15 0.15 0', contype='5', group='2')
    # 조향 -> 바퀴 (body 순서 = qpos 순서: 바퀴 몸이 팔보다 먼저라 qpos 는 [조향+바퀴 8, 왼팔, 오른팔])
    for w, x, y in R_STEER:
        st = ET.SubElement(rb, 'body', name='ranger_%s_steer' % w, pos=fmt([x, y, R_STEER_Z]))
        ET.SubElement(st, 'inertial', pos='0 0 0', mass='%g' % R_STEER_MASS, diaginertia='0.0017 0.0017 0.0017')
        ET.SubElement(st, 'joint', name='%s_steering_joint' % w, type='hinge', axis='0 0 1',
                      range='-%g %g' % (R_STEER_RANGE, R_STEER_RANGE), damping='0.5', armature='0.01')
        # 왼쪽(fl, rl) 조향 메시는 z 로 180도 (URDF visual rpy 그대로)
        ET.SubElement(st, 'geom', type='mesh', mesh='ranger_steer', rgba='0.2 0.2 0.2 1', contype='0', conaffinity='0', group='1',
                      **({'quat': '0 0 0 1'} if y > 0 else {}))
        wh = ET.SubElement(st, 'body', name='ranger_%s_wheel' % w, pos=fmt([0, 0, -R_WHEEL_DROP]))
        ET.SubElement(wh, 'inertial', pos='0 0 0', mass='%g' % R_WHEEL_MASS, diaginertia='0.0121 0.02 0.0121')
        # 축 +y 로 돌면 조향 0 에서 앞(+x)으로 간다
        ET.SubElement(wh, 'joint', name='%s_wheel' % w, type='hinge', axis='0 1 0', damping='0.05', frictionloss='0.02')
        # 오른쪽(fr, rr) 바퀴 메시는 x 로 180도 (URDF visual rpy 그대로)
        ET.SubElement(wh, 'geom', type='mesh', mesh='ranger_wheel', rgba='0.1 0.1 0.1 1', contype='0', conaffinity='0', group='1',
                      **({'quat': '0 1 0 0'} if y < 0 else {}))
        ET.SubElement(wh, 'geom', name='ranger_%s_wheel' % w, type='ellipsoid', size='%g %g 0.04' % (R_WHEEL_R, R_WHEEL_R),
                      quat='0.707107 0.707107 0 0', rgba='0.1 0.1 0.1 0', group='2', condim='6')
    return rb


def main(openarm_root):
    v2 = os.path.join(openarm_root, 'v2')
    common = load(os.path.join(v2, 'openarm_bimanual_common.xml'))
    model_xml = load(os.path.join(v2, 'openarm_bimanual_model.xml'))
    right = load(os.path.join(v2, 'components', 'right_arm.xml')).find('body')
    left = load(os.path.join(v2, 'components', 'left_arm.xml')).find('body')
    pedestal = load(os.path.join(v2, 'pedestal', 'openarm_pedestal.xml'))
    panda = open(os.path.join(ROBOTS, 'husky_panda_hand.xml')).read()

    # ---- 오른팔: 손가락 떼고 도구 프레임 + 패드 ----
    strip_fingers(right, keep_geoms=False)
    ee_r = [b for b in right.iter('body') if b.get('name') == 'openarm_right_ee_base_link'][0]
    for c in [c for c in ee_r if c.tag == 'camera']:
        ee_r.remove(c)   # OpenArm 손목 카메라는 안 쓴다(패드 대에 판다와 같은 wrist_cam 을 단다)
    # 판다 MASSAGE_PROBE 블록을 글자 그대로 가져온다. 플랜지 오프셋(0.107)만 바꾼다.
    m = re.search(r'(<body name="MASSAGE_PROBE" pos="0 0 0\.107">.*?</body>)\s*</body>\s*</body>\s*</body>\s*</body>\s*</body>\s*</body>\s*</body>\s*</body>\s*</body>', panda, re.S)
    probe_txt = m.group(1).replace('pos="0 0 0.107"', 'pos="0 0 %.4f"' % PROBE_MOUNT, 1)
    probe = ET.fromstring(probe_txt)
    # 패드 머리 꺾임 50도 -> 0도 (곧은 패드: 면 법선 = 대 축). 50도는 판다 j6 한계와 낮은 어깨 때문에 둔 값이다.
    # OpenArm 은 팔을 앞으로 수평에 가깝게 뻗는 자세가 편하고, 손목이 어깨 위로 못 가 대를 숙일 수 없다
    # (2026-11-24 런치: 등 법선 앙각 7도에서 50도 패드는 도달 해 0개. 곧은 패드는 도구축 0~15도, 거리 0.60~0.70 에서 여유 0.17).
    # 면 가운데(probe_tip, 대 축 z 0.220)는 그대로 두고 PALM 만 돌린다: 50도 때 PALM 원점에서 면 가운데까지 PALM z 0.0349.
    # PAD_TILT_DEG 로 다시 꺾는다: 판다와 같은 축 a = (-1,1,0)/sqrt2 둘레로 돌리고, 면 가운데는 대 축 z 0.220 에 둔다.
    palm = [b for b in probe.iter('body') if b.get('name') == 'PALM'][0]
    th = np.radians(PAD_TILT_DEG)
    ax = np.array([-1.0, 1.0, 0.0]) / np.sqrt(2.0)
    up = np.array([1.0, 1.0, 0.0]) / np.sqrt(2.0)          # a x z
    face = np.array([0.0, 0.0, 0.220])
    palm_pos = face - 0.0349 * (np.cos(th) * np.array([0, 0, 1.0]) + np.sin(th) * up)
    palm.set('pos', '%.5f %.5f %.5f' % tuple(palm_pos))
    if PAD_TILT_DEG == 0.0:
        palm.attrib.pop('quat', None)
    else:
        palm.set('quat', '%.6f %.6f %.6f 0' % (np.cos(th / 2), np.sin(th / 2) * ax[0], np.sin(th / 2) * ax[1]))
    neck = [g for g in palm.findall('geom') if g.get('name') == 'palm_wrist'][0]
    # 목: 대 끝(probe z 0.15)에서 패드 몸통(PALM z 0.014)까지. 대 끝을 PALM 프레임으로 옮긴다(축 a 둘레 -th 회전).
    v = np.array([0.0, 0.0, 0.15]) - palm_pos
    c, sn = np.cos(-th), np.sin(-th)
    stem_end = v * c + np.cross(ax, v) * sn + ax * ax.dot(v) * (1 - c)
    neck.set('fromto', '%.4f %.4f %.4f 0 0 0.014' % tuple(stem_end))
    # 판다에서 온 손목 카메라(D435 몸통 + wrist_cam)는 뺀다(2026-11-24 사용자). OpenArm 은 머리 ZED 로 본다.
    for g in [g for g in probe.findall('geom') if g.get('mesh') == 'd435']:
        probe.remove(g)
    for c in probe.findall('camera'):
        probe.remove(c)
    # 도구 프레임: ee_base_link 를 x 로 180도(z = 도구축 = ee 의 -z, 손가락 쪽) 돌린 뒤 z 로 -45도.
    # 판다 패드/카메라는 플랜지 (1,1)/sqrt2 방향을 "위"(긴 축, 카메라 화면 위)로 쓴다 - 판다 홈 j7 이 -45도라서다.
    # 그 방향을 ee 의 +x(팔을 늘어뜨렸을 때 앞, 팔을 앞으로 뻗으면 위)에 맞춘다. 이러면 팔이 시상면에 있을 때
    # 패드 긴 축이 연직면(척추 방향)에 선다. quat = Rx(pi) * Rz(-pi/4).
    c, s_ = math.cos(-math.pi / 8), math.sin(-math.pi / 8)
    tool = ET.SubElement(ee_r, 'body', name='tool_frame', pos='0 0 0', quat=fmt([0.0, c, -s_, 0.0]))
    tool.append(probe)

    # ---- 왼팔: 손가락 떼고 오른팔과 같은 패드 (2026-12-01 사용자: L 은 한 팔 가슴, 한 팔 등) ----
    # 2026-12-05: 짐벌(2)/칸(24) 관절도 오른 패드와 똑같이 둔다(이름만 left_). 굳은 패드는 등에 모서리로 닿고 랫풀다운으로
    # 어깨가 움직이면 0N <-> 6N 을 오갔다. 관절은 qpos 에서 왼팔과 오른팔 사이에 끼므로(N_LEFT_PAD_JOINTS 개)
    # 컨트롤러(franka_update)와 phri_simul 이 오른팔을 그만큼 건너뛰어 읽는다(n_left_pad_).
    strip_fingers(left, keep_geoms=False)
    ee_l = [b for b in left.iter('body') if b.get('name') == 'openarm_left_ee_base_link'][0]
    lprobe = copy.deepcopy(probe)
    assert sum(1 for _ in lprobe.iter('joint')) == N_LEFT_PAD_JOINTS, '패드 관절 수가 바뀌었다 - 컨트롤러 n_left_pad_ 도 바꿀 것'
    for el in lprobe.iter():
        if el.get('name'):
            el.set('name', 'left_' + el.get('name'))
    ET.SubElement(ee_l, 'body', name='left_tool_frame', pos='0 0 0', quat=fmt([0.0, c, -s_, 0.0])).append(lprobe)

    # ---- 어셈블 ----
    root = ET.Element('mujoco', model=NAME)
    ET.SubElement(root, 'compiler', angle='radian', meshdir='../meshes/')

    default = ET.SubElement(root, 'default')
    # 판다 패드 클래스(cue_*) 그대로
    pd = re.search(r'<default>(.*?)</default>\s*<compiler', panda, re.S).group(1)
    for el in ET.fromstring('<d>' + pd + '</d>'):
        default.append(el)
    # OpenArm 클래스. 이름이 씬의 viz/cls 와 겹치지 않게 oa_ 를 붙인다.
    oa = copy.deepcopy(common.find('default').find('default'))   # class="robot"
    for d in oa.iter('default'):
        d.set('class', 'oa_' + d.get('class'))
    for g in oa.iter('geom'):
        pass
    coll = [d for d in oa.iter('default') if d.get('class') == 'oa_collision'][0].find('geom')
    coll.set('contype', '5')   # 1(로봇/바닥) | 4(사람 conaffinity) - 판다 링크와 같다
    # 겉모습은 그룹 1 로. upstream 은 2 인데 우리 뷰어(mujoco_simulation.cpp)가 그룹 2(충돌 형상)를 숨겨 팔이 통째로 안 보였다.
    [d for d in oa.iter('default') if d.get('class') == 'oa_visual'][0].find('geom').set('group', '1')
    for p in [p for d in oa.iter('default') for p in d.findall('position')]:
        pass
    for d in oa.iter('default'):
        for p in d.findall('position'):
            d.remove(p)
    default.append(oa)

    def reclass(el):
        for e in el.iter():
            c = e.get('class')
            if c:
                e.set('class', 'oa_' + c if not c.startswith(('cue_', 'oa_')) else c)
    reclass(right); reclass(left)
    # 판다 패드는 class 를 cue_* 만 쓴다 - 위 reclass 가 건드리지 않는다.

    asset = ET.SubElement(root, 'asset')
    used_mesh = set()
    for tree in (right, left):
        for g in tree.iter('geom'):
            if g.get('mesh'):
                used_mesh.add(g.get('mesh'))
    base_r = [b for b in model_xml.find('worldbody') if b.get('name') == 'openarm_right_base_link'][0]
    base_l = [b for b in model_xml.find('worldbody') if b.get('name') == 'openarm_left_base_link'][0]
    for b in (base_r, base_l):
        reclass(b)
        for g in b.findall('geom'):
            used_mesh.add(g.get('mesh'))
    body_geoms = [g for g in pedestal.find('worldbody').findall('geom') if g.get('name', '').startswith('body_')]
    for g in body_geoms:
        used_mesh.add(g.get('mesh'))
    # 머리 ZED Mini (Full Option 의 위 카메라). 받침대 모델 그대로, 클래스만 우리 것으로.
    # 카메라는 1280x720 -> 640x360: mujoco_ros2_control 이 MJCF 카메라를 전부 60Hz 로 렌더한다(mujoco_cameras.cpp).
    zed = copy.deepcopy(pedestal.find(".//body[@name='openarm_body_zed_support_base_link']"))
    for g in zed.iter('geom'):
        g.set('class', 'oa_visual' if g.get('class') == 'pedestal_visual' else 'oa_collision')
        used_mesh.add(g.get('mesh'))
    for c in zed.iter('camera'):
        c.set('resolution', '640 360')
    # 마운트를 사람 쪽으로 세운다(2026-11-24 사용자 결정, 시뮬만): 공식 마운트는 62도 아래(작업대)를 봐서 3m 앞 사람이
    # 화면 위로 빠졌다(골반 -12도, 머리 +4도 vs 화면 -36~-88도). 몸체째 y 축으로 ZED_RAISE_DEG 들어 시선을 수평 아래 5도로.
    # ⚠ 실물도 이 각도 브래킷이 있어야 같은 화면이 나온다.
    zed.set('quat', fmt([math.cos(math.radians(-ZED_RAISE_DEG) / 2), 0, math.sin(math.radians(-ZED_RAISE_DEG) / 2), 0]))
    copy_files = []
    for src_root, tag in ((common, 'mesh'), (pedestal, 'mesh')):
        for el in src_root.find('asset').findall(tag):
            if el.get('name') in used_mesh:
                e = copy.deepcopy(el)
                copy_files.append(e.get('file'))
                e.set('file', 'openarm/' + e.get('file'))
                asset.append(e)
                used_mesh.discard(el.get('name'))
    assert not used_mesh, used_mesh
    used_mat = {g.get('material') for t in (right, left, base_r, base_l) for g in t.iter('geom') if g.get('material')}
    used_mat |= {g.get('material') for g in body_geoms if g.get('material')}
    used_mat |= {g.get('material') for g in zed.iter('geom') if g.get('material')}
    for src_root in (common, pedestal):
        for el in src_root.find('asset').findall('material'):
            if el.get('name') in used_mat or el.get('name') == 'collision_material':
                if asset.find("material[@name='%s']" % el.get('name')) is None:
                    asset.append(copy.deepcopy(el))

    wb = ET.SubElement(root, 'worldbody')
    tr, deck_z, riser = ranger_body(wb, asset), R_DECK_Z, R_RISER
    if riser > 0:
        ET.SubElement(tr, 'geom', name='openarm_riser', type='box', size='0.13 0.10 %g' % (riser / 2),
                      pos=fmt([COLUMN_X - 0.03, 0, deck_z + riser / 2]), rgba='0.25 0.25 0.27 1',
                      contype='5', group='1')   # 질량은 베이스 inertial 에 없다(무시됨, 몇 kg 수준)
    col = ET.SubElement(tr, 'body', name='openarm_body', pos=fmt([COLUMN_X, 0, deck_z + riser]))
    ET.SubElement(col, 'inertial', pos='-0.02 0 0.35', mass='%g' % COLUMN_MASS, diaginertia='0.2 0.2 0.01')
    for g in body_geoms:
        e = copy.deepcopy(g)
        e.set('class', 'oa_visual' if 'visual' in e.get('name') else 'oa_collision')
        col.append(e)
    col.append(zed)   # 받침대 바닥 기준 위치 그대로(기둥 꼭대기 0.743)
    arms = ET.SubElement(col, 'body', name='openarm_arm_origin', pos=fmt([0, 0, SHOULDER_Z]))
    # 왼팔 먼저 (qpos 순서: 바퀴 -> 왼팔 -> 오른팔, pinocchio 이름순과 같게)
    for b, arm in ((base_l, left), (base_r, right)):
        e = copy.deepcopy(b)
        for inc in e.findall('include'):   # upstream 은 팔을 include 로 붙인다 - 직접 넣는다
            e.remove(inc)
        e.append(arm)
        arms.append(e)

    # 오른팔 구동기: 판다와 같은 토크 모터. 한계는 관절 actuatorfrcrange(모터 최대 토크)가 자른다.
    act = ET.SubElement(root, 'actuator')
    # 구동기 순서: 조향 [fl, fr, rl, rr] -> 바퀴 [fl, fr, rl, rr] (phri_simul 이 이 순서로 쓴다)
    for w, _, _ in R_STEER:
        ET.SubElement(act, 'position', name='ranger_%s_steer_motor' % w, joint='%s_steering_joint' % w, kp='%g' % R_STEER_KP,
                      forcelimited='true', forcerange='-%g %g' % (R_STEER_TMAX, R_STEER_TMAX),
                      ctrllimited='true', ctrlrange='-%g %g' % (R_STEER_RANGE, R_STEER_RANGE))
    for w, _, _ in R_STEER:
        ET.SubElement(act, 'velocity', name='ranger_%s_wheel_motor' % w, joint='%s_wheel' % w, kv='%g' % R_WHEEL_KV,
                      forcelimited='true', forcerange='-%g %g' % (R_WHEEL_TMAX, R_WHEEL_TMAX))
    for i in range(1, 8):
        ET.SubElement(act, 'motor', name='openarm_right_joint%d_motor' % i, joint='openarm_right_joint%d' % i)
    for i in range(1, 8):
        ET.SubElement(act, 'motor', name='openarm_left_joint%d_motor' % i, joint='openarm_left_joint%d' % i)
    # 바퀴가 몸통 상자 안(위쪽 0.08m)에 들어가 있다 - 부모-자식이 아니라(조향 몸을 거친다) 따로 뺀다
    contact = ET.SubElement(root, 'contact')
    for w, _, _ in R_STEER:
        ET.SubElement(contact, 'exclude', body1='ranger', body2='ranger_%s_wheel' % w)
    sens = ET.fromstring(re.search(r'(<sensor>.*?</sensor>)', panda, re.S).group(1))
    # 왼 패드 센서는 뒤에 붙인다(앞 순서를 읽는 쪽이 그대로 읽게)
    for e in list(sens):
        ET.SubElement(sens, e.tag, name='left_' + e.get('name'), site='left_' + e.get('site'))
    root.append(sens)

    ET.indent(root, '  ')
    out = os.path.join(ROBOTS, NAME + '.xml')
    with open(out, 'w') as f:
        f.write('<!-- make_openarm_ranger.py 가 구운 파일이다. 손으로 고치지 말고 스크립트를 고쳐 다시 굽는다. -->\n')
        f.write(ET.tostring(root, encoding='unicode'))
        f.write('\n')
    print('wrote', out)

    # ---- 메시 복사 ----
    for rel in copy_files:
        dst = os.path.join(MESHES, 'openarm', rel)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy2(os.path.join(v2, 'assets', rel), dst)
    shutil.copy2(os.path.join(openarm_root, 'LICENSE'), os.path.join(MESHES, 'openarm', 'LICENSE'))

    write_urdf(out)


# ---------------------------------------------------------------------------
# pinocchio URDF: MJCF 를 컴파일해 수치를 뽑는다.
#   v_x, v_y (prismatic) -> v_t (yaw) -> base_link [Ranger(조향/바퀴 포함) + 기둥 + 왼팔 + 오른팔 받침, 한 덩어리]
#     -> drive_base_x/y/yaw (몸체 속도 관절, 질량 거의 0)
#     -> openarm_left_joint1..7  (joint7 프레임 = ee_base_link, 손 모양 질량을 link7 에 합친다)
#     -> openarm_right_joint1..7 (joint7 프레임 = tool_frame, 패드 질량을 link7 에 합친다)
#   mobile_frame (fixed): 기둥 중심, 상판 높이. 베이스 태스크가 끄는 점(판다의 panda_joint1 자리).
#   panda_link0 자리: openarm_right_link0 (fixed, 오른팔 받침). 왼팔은 openarm_left_link0.
# ---------------------------------------------------------------------------
ARM = {s: ['openarm_%s_link%d' % (s, k) for k in range(1, 7)] + ['openarm_%s_ee_base_link' % s] for s in ('left', 'right')}


def rpy(R):
    # URDF rpy = Rz(y) Ry(p) Rx(r)
    p = math.asin(-max(-1.0, min(1.0, R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2]); y = math.atan2(R[1, 0], R[0, 0])
    else:
        r = math.atan2(-R[1, 2], R[1, 1]); y = 0.0
    return (r, p, y)


def lump(m, d, bodies, frame_pos, frame_R):
    """bodies 질량/관성을 frame 기준 하나로 합친다 (qpos0 자세)."""
    M = 0.0; c = np.zeros(3); I = np.zeros((3, 3))
    items = []
    for b in bodies:
        mb = m.body_mass[b]
        if mb <= 0:
            continue
        com_w = d.xipos[b]
        R_i = d.ximat[b].reshape(3, 3)
        I_w = R_i @ np.diag(m.body_inertia[b]) @ R_i.T
        items.append((mb, com_w, I_w)); M += mb; c += mb * com_w
    c /= M
    for mb, com_w, I_w in items:
        r = com_w - c
        I += I_w + mb * (r @ r * np.eye(3) - np.outer(r, r))
    c_loc = frame_R.T @ (c - frame_pos)
    I_loc = frame_R.T @ I @ frame_R
    return M, c_loc, I_loc


def inertial_xml(M, c, I):
    return ('<inertial><origin xyz="%s" rpy="0 0 0"/><mass value="%.6g"/>'
            '<inertia ixx="%.6g" ixy="%.6g" ixz="%.6g" iyy="%.6g" iyz="%.6g" izz="%.6g"/></inertial>'
            % (fmt(c), M, I[0, 0], I[0, 1], I[0, 2], I[1, 1], I[1, 2], I[2, 2]))


def write_urdf(robot_xml):
    # 로봇만 바닥과 같이 컴파일한다
    scene = ('<mujoco><include file="%s"/><worldbody><geom type="plane" size="5 5 .1" pos="0 0 -0.25"/></worldbody></mujoco>'
             % os.path.basename(robot_xml))
    tmp = os.path.join(ROBOTS, '_tmp_%s_scene.xml' % NAME)
    open(tmp, 'w').write(scene)
    try:
        m = mujoco.MjModel.from_xml_path(tmp)
    finally:
        os.remove(tmp)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
    jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
    pose = lambda b: (d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy())

    def subtree(b):
        return [i for i in range(m.nbody) if _is_desc(m, i, b)]

    root_body = bid('ranger')
    p0, R0 = pose(root_body)
    arm_ids = {s: [bid(n) for n in ARM[s]] for s in ARM}
    # 조향/바퀴 몸(20kg)은 base_link 에 합친다 - pinocchio 는 바퀴를 모른다(전방향 평면 베이스)
    link7_bodies = {s: subtree(arm_ids[s][-1]) for s in ARM}
    excluded = set()
    for s in ARM:
        excluded |= set(arm_ids[s][:-1]) | set(link7_bodies[s])
    base_bodies = [b for b in subtree(root_body) if b not in excluded]

    L = ['<?xml version="1.0"?>', '<!-- make_openarm_ranger.py 가 %s.xml 컴파일 값으로 구웠다. 손으로 고치지 말 것. -->' % NAME,
         '<robot name="%s">' % NAME]
    planar = []
    for n, typ, axis, parent, child in (('v_x_joint', 'prismatic', '1 0 0', 'v_x_link', 'v_y_link'),
                                        ('v_y_joint', 'prismatic', '0 1 0', 'v_y_link', 'v_t_link'),
                                        ('v_t_joint', 'revolute', '0 0 1', 'v_t_link', 'base_link')):
        planar.append('<link name="%s"/>' % parent)
        planar.append('<joint name="%s" type="%s"><origin xyz="0 0 0" rpy="0 0 0"/><parent link="%s"/><child link="%s"/>'
                      '<axis xyz="%s"/><limit lower="-1e4" upper="1e4" effort="1e4" velocity="1e4"/></joint>'
                      % (n, typ, parent, child, axis))
    body = []
    body.append('<link name="base_link">%s</link>' % inertial_xml(*lump(m, d, base_bodies, p0, R0)))
    # 몸체 속도 관절(구동 입력 = 몸체 [vx, vy, w]). RobotWrapper 가 drive_base_x 이름으로 전방향 베이스를 알아본다.
    # 이름이 openarm_* 보다 앞서야 한다: pinocchio 는 형제 관절을 이름순으로 번호 매긴다(판다: husky_* < panda_*).
    # 질량은 거의 0 (ABA 가 특이하지 않을 만큼만).
    dummy = []
    tiny = '<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="1e-3"/><inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/></inertial>'
    for n, typ, axis in (('drive_base_x', 'prismatic', '1 0 0'), ('drive_base_y', 'prismatic', '0 1 0'),
                         ('drive_base_yaw', 'revolute', '0 0 1')):
        dummy.append('<link name="%s_link">%s</link>' % (n, tiny))
        dummy.append('<joint name="%s" type="%s"><origin xyz="0 0 0" rpy="0 0 0"/><parent link="base_link"/>'
                     '<child link="%s_link"/><axis xyz="%s"/><limit lower="-1e4" upper="1e4" effort="1e4" velocity="1e4"/></joint>'
                     % (n, typ, n, axis))
    # 베이스 태스크 프레임: 기둥 중심, 상판 높이
    pc, Rc = pose(bid('openarm_body'))
    body.append('<link name="mobile_link"/>')
    body.append('<joint name="mobile_frame" type="fixed"><origin xyz="%s" rpy="0 0 0"/><parent link="base_link"/>'
                '<child link="mobile_link"/></joint>' % fmt(R0.T @ (pc - p0)))
    # 팔 받침 (panda_link0 자리) + 7축. 왼팔 먼저 써도 pinocchio 는 이름순으로 번호를 매긴다.
    tools = {'right': bid('tool_frame'), 'left': bid('left_tool_frame')}
    for side in ('left', 'right'):
        pb, Rb = pose(bid('openarm_%s_base_link' % side))
        body.append('<link name="openarm_%s_link0"/>' % side)
        body.append('<joint name="openarm_%s_link0_joint" type="fixed"><origin xyz="%s" rpy="%s"/><parent link="base_link"/>'
                    '<child link="openarm_%s_link0"/></joint>' % (side, fmt(R0.T @ (pb - p0)), fmt(rpy(R0.T @ Rb)), side))
        parent_name, pp, Rp = 'base_link', p0, R0
        for k, b in enumerate(arm_ids[side]):
            j = m.body_jntadr[b]
            assert m.body_jntnum[b] == 1
            jname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
            p, R = pose(b)
            axis = m.jnt_axis[j].copy()
            lo, hi = m.jnt_range[j]
            frc = m.jnt_actfrcrange[j][1]
            bodies = [b]
            if k == 6:
                bodies = link7_bodies[side]
                if True:   # joint7 프레임을 도구 프레임으로 (회전만, 원점은 같다). 왼팔도 패드를 단 뒤로 같게(2026-12-02)
                    _, R_t = pose(tools[side])
                    axis = R_t.T @ R @ axis
                    R = R_t
            lname = 'openarm_%s_link%d' % (side, k + 1)
            body.append('<link name="%s">%s</link>' % (lname, inertial_xml(*lump(m, d, bodies, p, R))))
            body.append('<joint name="%s" type="revolute"><origin xyz="%s" rpy="%s"/><parent link="%s"/><child link="%s"/>'
                        '<axis xyz="%s"/><limit lower="%.6g" upper="%.6g" effort="%g" velocity="10"/></joint>'
                        % (jname, fmt(Rp.T @ (p - pp)), fmt(rpy(Rp.T @ R)), parent_name, lname, fmt(np.round(axis, 9)), lo, hi, frc))
            parent_name, pp, Rp = lname, p, R
    tail = ['</robot>']
    with open(os.path.join(ROBOTS, NAME + '.urdf'), 'w') as f:
        f.write('\n'.join(L + planar + dummy + body + tail) + '\n')
    # rviz: 평면 관절 빼고 뿌리 링크를 phri_simul 이 내는 odom TF 의 자식(<ns>_rviz_base_link, ns1)으로
    rviz = '\n'.join(L + body + tail) + '\n'
    rviz = rviz.replace('<link name="base_link">', '<link name="ns1_rviz_base_link">').replace('<parent link="base_link"/>', '<parent link="ns1_rviz_base_link"/>')
    with open(os.path.join(ROBOTS, NAME + '_rviz.urdf'), 'w') as f:
        f.write(rviz)
    print('wrote', NAME, 'urdf / rviz urdf, base mass %.2f kg, right link7 mass %.3f kg'
          % (sum(m.body_mass[b] for b in base_bodies), sum(m.body_mass[b] for b in link7_bodies['right'])))


def _is_desc(m, i, root):
    while True:
        if i == root:
            return True
        if i == 0:
            return False
        i = m.body_parentid[i]


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
