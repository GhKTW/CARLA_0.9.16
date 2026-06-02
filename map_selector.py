import carla

# 1. 서버 연결
client = carla.Client('localhost', 2000)
client.set_timeout(10.0)

# 2. 맵 목록 가져오기
maps = client.get_available_maps()

if not maps:
    raise RuntimeError("❌ 사용 가능한 맵이 없습니다")

# 3. 번호와 함께 출력
print("=== 사용 가능한 맵 리스트 ===")
for i, m in enumerate(maps):
    print(f"[{i}] {m}")

# 4. 사용자 입력 받기
while True:
    try:
        idx = int(input("\n실행할 맵 번호를 입력하세요: "))
        if 0 <= idx < len(maps):
            break
        else:
            print("❗ 범위 내 번호를 입력하세요")
    except ValueError:
        print("❗ 숫자를 입력하세요")

# 5. 선택된 맵 이름 처리
selected_map_full = maps[idx]            # /Game/Carla/Maps/docker7
selected_map_name = selected_map_full.split('/')[-1]  # docker7

print(f"\n👉 선택한 맵: {selected_map_name}")

# 6. 맵 로드
client.load_world(selected_map_name)

# 7. 현재 맵 확인
world = client.get_world()
print(f"✅ 현재 맵: {world.get_map().name}")