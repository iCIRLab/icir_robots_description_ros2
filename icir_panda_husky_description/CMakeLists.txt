cmake_minimum_required(VERSION 3.8)
project(icir_panda_husky_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch meshes robots rviz
  DESTINATION share/${PROJECT_NAME}
)

# 랫풀다운 하는 SMPL-X 사람. mujoco_simulation_phri.xml 이 include 한다.
#
# 원본은 icir_tutorial_pinocchio/utility/make_smplx_humanoid.py 가 icir_gen3_description
# 쪽에 구워둔 것이고, git 에 없다(SMPL-X 모델 라이선스). 여기서 복사해 오는 이유는
# MuJoCo 가 메시 경로를 "메인 씬 파일 디렉터리" 기준으로 풀기 때문이다 - 사람만 다른
# 패키지에서 include 하면 씬은 읽히지만 메시를 못 찾는다. 그래서 MJCF 는 robots/ 로,
# 메시는 meshes/smplx_humanoid/ 로 이 패키지 share 안에 나란히 놓는다(생성물의
# '../meshes/smplx_humanoid' 참조가 그대로 맞는다).
#
# 아직 안 구웠으면 경고만 하고 넘어간다. 이 패키지의 나머지(로봇 모델)는 사람 없이도
# 쓸모가 있고, 씬을 실제로 띄울 때 MuJoCo 가 없는 include 를 알려준다.
find_package(icir_gen3_description REQUIRED)
set(_smplx_share "${icir_gen3_description_DIR}/../7dof")
if(EXISTS "${_smplx_share}/urdf/smplx_humanoid.xml")
  install(FILES "${_smplx_share}/urdf/smplx_humanoid.xml"
          DESTINATION share/${PROJECT_NAME}/robots)
  install(DIRECTORY "${_smplx_share}/meshes/smplx_humanoid"
          DESTINATION share/${PROJECT_NAME}/meshes)
else()
  message(WARNING
    "smplx_humanoid.xml 이 없어 사람 없이 설치합니다. "
    "icir_tutorial_pinocchio/utility/make_smplx_humanoid.py 를 돌린 뒤 "
    "이 패키지를 다시 빌드하십시오.")
endif()

# 손목 카메라 겉모습(RealSense D435). realsense2_description 은 D435 를 DAE 로만 주는데
# MuJoCo 는 STL/OBJ/MSH 만 읽는다. 그래서 빌드할 때 utility/dae_to_stl.py 로 굽는다.
#
# 0.3mm 정점 병합을 거는 이유: 원본이 231,186 삼각형인데 MuJoCo 의 STL 디코더는
# 20만 면을 넘기면 거부한다(본체 하나가 200,489개다). 0.3mm 격자로 합치면 64,396개로
# 줄고 90x25x25mm 실물 치수는 그대로다.
#
# 결과물을 git 에 넣지 않는 이유는 DAE 가 이미 저장소에 있어서다 - 같은 입력에서 언제든
# 다시 굽는다.
find_package(realsense2_description REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(_d435_dae "${realsense2_description_DIR}/../meshes/d435.dae")
set(_d435_stl "${CMAKE_CURRENT_BINARY_DIR}/d435.stl")
if(EXISTS "${_d435_dae}")
  add_custom_command(
    OUTPUT "${_d435_stl}"
    COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/utility/dae_to_stl.py"
            "${_d435_dae}" "${_d435_stl}" 0.3
    DEPENDS "${_d435_dae}" "${CMAKE_CURRENT_SOURCE_DIR}/utility/dae_to_stl.py"
    COMMENT "d435.dae -> d435.stl (0.3mm 정점 병합)")
  add_custom_target(d435_mesh ALL DEPENDS "${_d435_stl}")
  install(FILES "${_d435_stl}" DESTINATION share/${PROJECT_NAME}/meshes)
else()
  message(WARNING "d435.dae 를 못 찾았습니다: ${_d435_dae}")
endif()

ament_package()
