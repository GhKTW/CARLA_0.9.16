import carla

# 서버 연결
client = carla.Client('localhost', 2000)
client.set_timeout(10.0)

world = client.get_world()

# 블루프린트 라이브러리 가져오기
blueprint_library = world.get_blueprint_library()

# vehicle.* 필터로 차량만 가져오기
vehicle_blueprints = blueprint_library.filter('vehicle.*')

# 출력
for i, bp in enumerate(vehicle_blueprints):
    print(f"[{i}] {bp.id}")