extends Node3D
## BeaconSim 앱 (Godot 프런트엔드). 백엔드(beacon_sim/server.py)와 TCP 로 연결.
## 화면: 3D 월드(고품질) + 센서 표시 + 사이드바(설정 탭·이벤트) / 재생 바 / 상황판 / 카메라 패널 / 도움말.
## 조작: 마우스 시점, 방향키 비콘 주행, 단축키 (F1 도움말).

const BeaconWorld = preload("res://world.gd")
const K = preload("res://ui_kit.gd")
const Sidebar = preload("res://sidebar.gd")
const StartScreen = preload("res://start.gd")
const ResultDialog = preload("res://result_dialog.gd")
const FX = preload("res://fx.gd")
const UX = preload("res://ux.gd")

const SENSOR_MASK := 1 | 2 | 8 | 16           # 센서 카메라: 오버레이(4)·비콘 자신(32) 빼고 전부
	# (비콘 몸체는 실제 카메라 시야 밖 — 센서타워 자세와 카메라가 한 프레임 어긋나면 몸체 안쪽이 찍히던 것 방지)
const VIEW_KEYS := ["pandar", "tele", "radar", "radar_fov", "gnss", "camera", "labels", "vehicles", "scc", "robot",
	"markers", "lanelet", "terrain", "tunnel", "auto_roof", "env_view", "legend"]

var args := {}
var tcp := StreamPeerTCP.new()
var rx := PackedByteArray()
var world: Node3D = null
var world_seq := -1
var world_msg := {}
var hello := {}
var st := {}                       # 최근 state
var main_cam: Camera3D
var neutral_env: Environment
var sensor_sv: SubViewport
var sensor_cam: Camera3D
var label_sv: SubViewport          # 카메라 정답 라벨 (같은 시점, 라벨 레이어만)
var label_cam: Camera3D
var show_labels := false
var panel_mat: ShaderMaterial
var rain_main: GPUParticles3D
var rain_sensor: GPUParticles3D
var orbit := {"target": Vector3.ZERO, "dist": 30.0, "yaw": 0.0, "pitch": deg_to_rad(20)}
var follow := true
var show := {"pandar": true, "tele": true, "radar": true, "radar_fov": false, "gnss": true, "camera": true,
	"labels": true, "vehicles": true, "scc": true, "robot": true, "markers": true, "lanelet": false, "terrain": true,
	"tunnel": true, "auto_roof": true, "env_view": true, "legend": true}
var pandar_color := 0
var ui_zoom := 0.0
var veh_dims: Array = []
var robot_T := Transform3D()
var robot_h_prev := INF                      # 직전 비콘 방위 (추적 시점용)
var drive_t := 0.0
var cam_next := 0.0
var cam_busy := false
# 오버레이
var pc_nodes := {}
var pandar_last := {}
var radar_pts: MeshInstance3D
var radar_boxes: MultiMeshInstance3D
var radar_edges: MultiMeshInstance3D
var fan_node: Node3D
var fan_local := Transform3D()
var gnss_mesh: MeshInstance3D
var gnss_trail := PackedVector3Array()
var gnss_trail_col := PackedColorArray()
var truth_trail := PackedVector3Array()
var trail_mesh: MeshInstance3D
var last_gnss_t := -1.0
var scc_mesh: MeshInstance3D
var scc_lines: MeshInstance3D
var lane_mesh: MeshInstance3D
var acc_mesh: MeshInstance3D
var lbl_acc: Label3D
var lbl_beacon: Label3D
var veh_lbls: Array = []
# UI
var font_body: FontFile
var font_bold: FontFile
var ui: Control
var sidebar: PanelContainer
var loading: Label
var playbar: PanelContainer
var btn_pause: Button
var speed_btns: Array = []
var lbl_time: Label
var lbl_env: Label
var lbl_cmd: Label
var lbl_ros: Label
var btn_mast: Button
var btn_warn: Button
var btn_search: Button
var toggles := {}
var dash := {}
var dash_panel: PanelContainer
var legend_box: VBoxContainer
var cam_panel: PanelContainer
var help_layer: Control
var start_ui: Control
var result_dlg: Control
var mode_msg := {}
var ux: Control                    # 토스트 · 스낵바 · 생성 단계 · 명령 팔레트 · 처음 안내
var live_chip: Label
var apply_btn: Button
var side_btn: Button
var dash_btn: Button
var sidebar_open := true
var auto_collapsed := false
var onb_shown := false
var quick_box: HFlowContainer
var quick_sig := ""
var last_counts := {}
var world_deferred := false
var world_loading := false
var defer_frames := 0
var shot_path := ""
var shot_at := -1.0
var shot_clean := ""                       # README 캡처: "all" = UI·표시(레이어 4) 숨김, "ui" = UI 만 숨김
var perf_t := 0.0

# ================================================================== 시작
func start(a: Dictionary) -> void:
	args = a
	shot_path = args.get("shot", "")
	DisplayServer.window_set_title("BeaconSim")
	# 화면 갱신 상한: 제한이 없으면 Godot 이 GPU 를 다 써서 RGL(LiDAR·레이더 광선추적)이 느려진다
	Engine.max_fps = int(args.get("max-fps", "60"))
	get_window().min_size = Vector2i(1100, 700)
	main_cam = Camera3D.new()
	main_cam.fov = 50.0
	main_cam.near = 0.3
	main_cam.far = 9000.0
	main_cam.current = true
	add_child(main_cam)
	neutral_env = _neutral_env()
	_build_overlays()
	_build_ui()
	if args.has("camera-only"):                 # 서버 수집: 메인 3D 화면·UI 는 그리지 않고 센서 카메라만
		get_viewport().disable_3d = true
		get_window().min_size = Vector2i(64, 64)
		for c in get_children():
			if c is CanvasLayer or c is Control:
				c.visible = false
	if args.has("font-medium"):                  # 창이 처음 그려질 때부터 한글·아이콘 폰트 사용
		_load_fonts({"Medium": args["font-medium"], "Bold": args.get("font-bold", args["font-medium"])},
			args.get("font-icons", ""))
	get_window().size_changed.connect(_on_resize)
	_on_resize()
	tcp.connect_to_host("127.0.0.1", int(args.get("port", "0")))
	if args.has("selftest"):
		var t: Node
		if OS.get_environment("BEACONSIM_EXITTEST") != "":
			t = preload("res://exittest.gd").new()
		elif OS.get_environment("BEACONSIM_UXTEST") != "":
			t = preload("res://uxtest.gd").new()
		else:
			t = preload("res://selftest.gd").new()
		add_child(t)
		t.run(self, args["selftest"])

func _notification(what: int) -> void:
	if what == NOTIFICATION_WM_CLOSE_REQUEST:
		_send({"type": "quit"})
		get_tree().quit()

func _on_resize() -> void:
	var s := get_window().size
	var z := ui_zoom
	if z <= 0.0:
		z = clampf(minf(s.y / 1000.0, s.x / 1700.0), 0.75, 3.0)
	get_window().content_scale_factor = snappedf(z, 0.05)

func _neutral_env() -> Environment:
	var e := Environment.new()
	var sky := Sky.new()
	var sm := ProceduralSkyMaterial.new()
	sky.sky_material = sm
	e.background_mode = Environment.BG_SKY
	e.sky = sky
	e.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	e.tonemap_mode = Environment.TONE_MAPPER_ACES
	e.ssao_enabled = true
	return e

# ================================================================== 네트워크
func _send(d: Dictionary) -> void:
	if tcp.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		return
	var js := JSON.stringify(d).to_utf8_buffer()
	var h := PackedByteArray()
	h.resize(8)
	h.encode_u32(0, js.size())
	h.encode_u32(4, 0)
	tcp.put_data(h + js)

func _net() -> void:
	tcp.poll()
	var s := tcp.get_status()
	if s == StreamPeerTCP.STATUS_ERROR or (s == StreamPeerTCP.STATUS_NONE and world_seq >= 0):
		get_tree().quit()
		return
	if s != StreamPeerTCP.STATUS_CONNECTED:
		return
	var n := tcp.get_available_bytes()
	if n > 0:
		var r := tcp.get_data(n)
		rx.append_array(r[1])
	if defer_frames > 0:              # 장면 읽기 전에 '화면' 단계와 막을 먼저 그리게 몇 프레임 기다림
		defer_frames -= 1
		return
	if world_loading:                 # 새 장면을 작업 스레드에서 읽는 중: 메시지는 쌓아 두고 화면만 그림
		return
	var off := 0
	var latest_state := {}
	var latest_bin := PackedByteArray()
	while rx.size() - off >= 8:
		var jl := rx.decode_u32(off)
		var bl := rx.decode_u32(off + 4)
		if rx.size() - off < 8 + jl + bl:
			break
		var msg = JSON.parse_string(rx.slice(off + 8, off + 8 + jl).get_string_from_utf8())
		var bin := rx.slice(off + 8 + jl, off + 8 + jl + bl)
		off += 8 + jl + bl
		if typeof(msg) != TYPE_DICTIONARY:
			continue
		var t_h := Time.get_ticks_msec()
		if msg["type"] == "state":          # 상태는 마지막 것만 적용
			latest_state = msg
			latest_bin = bin
		elif msg["type"] == "world" and not world_deferred:
			# 장면 읽기(메인 스레드, 수 초)는 화면을 멈추게 한다 → 먼저 마지막 단계·가림막을 그린 뒤 다음 프레임에 읽음
			world_deferred = true
			defer_frames = 2
			ux.set_build(true, 4, 5)
			ux.curtain_cover()
			off -= 8 + jl + bl
			break
		else:
			if msg["type"] == "world":
				world_deferred = false
				_handle(msg, bin)
				break                       # 이 뒤 메시지는 새 장면이 준비된 뒤에
			_handle(msg, bin)
		if BeaconWorld.perf and Time.get_ticks_msec() - t_h > 50:
			print("SLOW handle %s %d ms" % [msg["type"], Time.get_ticks_msec() - t_h])
	if off > 0:
		rx = rx.slice(off)
	if not latest_state.is_empty():
		_on_state(latest_state, latest_bin)

func _arr(msg: Dictionary, bin: PackedByteArray, name: String) -> PackedByteArray:
	var d: Array = msg["arrays"][name]
	return bin.slice(int(d[0]), int(d[0]) + int(d[1]))

func _handle(m: Dictionary, bin: PackedByteArray) -> void:
	match m["type"]:
		"hello":
			hello = m
			_load_fonts(m["fonts"], m["icons"])
			_setup_sensor_camera(m["camera"])
			sidebar.set_version(str(m["version"]))
			start_ui.set_version(str(m["version"]))
		"ui":
			sidebar.set_tabs(m["tabs"])
			start_ui.set_tabs(m["start_tabs"])
		"values":
			sidebar.set_values(m["values"])
			start_ui.set_values(m["values"])
			_apply_view()
			_apply_ux(m["values"])
		"toast":
			ux.toast(str(m["text"]), str(m.get("kind", "info")), bool(m.get("undo", false)))
			if str(m.get("kind", "")) == "error" and _last_btn != null and is_instance_valid(_last_btn):
				FX.shake(_last_btn)
		"mode":
			_on_mode(m)
		"info":
			sidebar.set_info(m["info"])
		"world":
			_on_world(m, bin)
		"pc":
			_on_pc(m, bin)
		"radar":
			_on_radar(m, bin)
		"log":
			for ln in m["lines"]:
				sidebar.add_log(ln)
			start_ui.set_logs(sidebar.feed_lines)
		"cam_req":
			_capture_for_ros(m)
		"bye":
			get_tree().quit()

# ================================================================== 설정 값 (사이드바·재생 바 → 백엔드)
func _on_edit(k: String, v: Variant) -> void:
	if k == "view.ui_zoom_auto" and not v:                  # 자동 끔 → 지금 배율에서 시작
		var cur := get_window().content_scale_factor
		_send({"type": "set", "k": k, "v": v})
		sidebar.set_widget(k, v)
		k = "view.ui_zoom"
		v = snappedf(cur, 0.05)
	sidebar.set_widget(k, v)
	start_ui.form.set_widget(k, v)
	if k == "view.follow":
		follow = bool(v)
		return
	_send({"type": "set", "k": k, "v": v})
	if k.begins_with("view."):
		_apply_view()

var _last_btn: Control = null

## 화면 경험 값: 움직임 줄이기 · 즐겨찾기 · 빠른 프리셋 · 카메라 창 크기 · 처음 안내
func _apply_ux(v: Dictionary) -> void:
	K.reduce_motion = bool(v.get("view.reduce_motion", false))
	sidebar.set_favs(v.get("view.favorites", []))
	var q: Array = v.get("quick", [])
	if JSON.stringify(q) != quick_sig:
		quick_sig = JSON.stringify(q)
		for c in quick_box.get_children():
			c.queue_free()
		for i in range(q.size()):
			var b := K.btn(str(q[i]), "빠른 프리셋: 조건 묶음을 한 번에 (적용하면 재시작, 스낵바로 되돌리기)")
			b.add_theme_font_size_override("font_size", 12)
			b.add_theme_stylebox_override("normal", K.panel_style(Color(K.TEAL, 0.12), 999, 9))
			b.add_theme_stylebox_override("hover", K.panel_style(Color(K.TEAL, 0.24), 999, 9))
			b.add_theme_color_override("font_color", K.TEAL)
			var idx := i
			b.pressed.connect(func(): _on_action("quick", idx))
			quick_box.add_child(b)
	var cs := int(v.get("view.cam_size", 1))
	if cam_panel != null:
		var tr: TextureRect = cam_panel.get_node("v/img")
		var w: float = [360.0, 500.0, 760.0][clampi(cs, 0, 2)]
		var c: Dictionary = hello.get("camera", {})
		var ar: float = float(c.get("height", 1200)) / float(c.get("width", 1920))
		tr.custom_minimum_size = Vector2(w, w * ar)
		cam_panel.size = Vector2.ZERO
	if not bool(v.get("view.onboarded", true)) and not onb_shown and shot_path == "" and not args.has("selftest"):
		onb_shown = true
		ux.show_onboarding()
	elif bool(v.get("view.onboarded", true)):
		onb_shown = false

func _on_action(name: String, arg: Variant = null) -> void:
	var fo := get_viewport().gui_get_focus_owner()
	var hov := get_viewport().gui_get_hovered_control()
	_last_btn = hov if hov is BaseButton else (fo if fo is BaseButton else null)
	if name == "onboarding":
		_send({"type": "action", "name": name, "arg": arg})
		onb_shown = true
		ux.show_onboarding()
		return
	if name == "cam":
		_preset(str(arg))
		return
	if name == "show_result":
		if typeof(mode_msg.get("result")) == TYPE_DICTIONARY:
			result_dlg.show_result(mode_msg["result"])
		return
	_send({"type": "action", "name": name, "arg": arg})

## 모드 상태: 시작 화면 ↔ 개발/시험 화면, 시험 카드, 변경 배너, 결과 창
func _on_mode(m: Dictionary) -> void:
	mode_msg = m
	var home: bool = m.get("mode") == null or m.get("mode") == "regress"
	start_ui.visible = home
	sidebar.set_mode(m)
	start_ui.set_mode(m)
	sidebar.set_changed(m.get("changed_keys", []))
	var nch: int = m.get("changed_keys", []).size()
	if apply_btn != null:
		apply_btn.visible = nch > 0 and m.get("mode") in ["dev", "test"]
		apply_btn.text = K.ic(K.I_ROTATE) + "  적용 (%d)" % nch
		FX.pulse(apply_btn, apply_btn.visible, 0.6)
	var bs = m.get("build_stage")
	if m.get("building", false) and not home and typeof(bs) == TYPE_ARRAY:
		loading.visible = false
		if not ux.build_on:
			sidebar.form.set_skeleton()
		ux.set_build(true, int(bs[0]), int(bs[1]))
	if m.get("result_new", false) and typeof(m.get("result")) == TYPE_DICTIONARY:
		result_dlg.show_result(m["result"])

## 화면 표시 값(view.*)을 3D·UI 에 반영
func _apply_view() -> void:
	var vals: Dictionary = sidebar.vals
	for k in VIEW_KEYS:
		if vals.has("view." + k):
			show[k] = bool(vals["view." + k])
	for k in toggles:
		toggles[k].set_pressed_no_signal(show[k])
	var pc := int(vals.get("view.pandar_color", 0))
	if pc != pandar_color:
		pandar_color = pc
		_show_pandar()
	var z := 0.0 if vals.get("view.ui_zoom_auto", true) else float(vals.get("view.ui_zoom", 0.0))
	if z != ui_zoom:
		ui_zoom = z
		_on_resize()
	if int(vals.get("view.log_filter", 0)) != sidebar.feed_filter:
		sidebar._set_feed_filter(int(vals.get("view.log_filter", 0)), false)
	sidebar.set_widget("view.follow", follow)
	legend_box.visible = show["legend"]
	_set_main_env()

# ================================================================== 월드
func _on_world(m: Dictionary, bin: PackedByteArray) -> void:
	loading.visible = false
	ux.set_build(true, 4, 5)                           # 마지막 단계: 화면이 장면을 불러옴
	var t_w := Time.get_ticks_msec()
	if BeaconWorld.perf:
		print("WORLD 받음 %.3f" % Time.get_unix_time_from_system())
	await get_tree().process_frame
	if world == null:
		world = BeaconWorld.new()
		add_child(world)
	world_loading = true                                   # 읽는 동안 다른 메시지는 미뤄 둠 (새 장면이 준비된 뒤 처리)
	var reused: bool = await world.load_scene(m["scene"])    # 같은 맵이면 도로·지형은 그대로 두고 차량·환경만 새로
	world_loading = false
	if BeaconWorld.perf:
		print("WORLD 정적 장면 재사용 ", reused)
	world_seq = int(m["seq"])
	world_msg = m
	veh_dims = m["veh_dims"]
	rain_main = world.make_weather()
	rain_sensor = world.make_weather()
	_set_main_env()
	for k in pc_nodes:
		pc_nodes[k].mesh = null
	pandar_last = {}
	gnss_trail = PackedVector3Array()
	gnss_trail_col = PackedColorArray()
	truth_trail = PackedVector3Array()
	last_gnss_t = -1.0
	if m.has("arrays") and m["arrays"].has("lane_pts"):
		var p := _arr(m, bin, "lane_pts").to_vector3_array()
		var c := _arr(m, bin, "lane_cols").to_color_array()
		lane_mesh.mesh = _prim_mesh(Mesh.PRIMITIVE_LINES, p, c)
	if m.has("arrays") and m["arrays"].has("fan_tri") and m.get("radar_T") != null:
		_build_fan(_arr(m, bin, "fan_tri").to_vector3_array(), _arr(m, bin, "fan_col").to_color_array(),
			_arr(m, bin, "fan_edge").to_vector3_array())
		fan_local = BeaconWorld.xf(m["radar_T"])
	var a: Array = m["accident"]
	var ap := Vector3(a[0], a[1], a[2])
	acc_mesh.mesh = _prim_mesh(Mesh.PRIMITIVE_LINES, PackedVector3Array([ap, ap + Vector3(0, 6, 0)]),
		PackedColorArray([K.AMBER, K.AMBER]))
	lbl_acc.position = ap + Vector3(0, 6.6, 0)
	loading.visible = false
	ux.set_build(false)
	ux.curtain_reveal()                                # 가림막이 서서히 걷히며 새 장면이 드러남
	_preset("beacon")
	BeaconWorld.tlog("구성 끝", t_w)
	await get_tree().process_frame
	BeaconWorld.tlog("첫 화면", t_w)
	await get_tree().process_frame
	BeaconWorld.tlog("둘째 화면", t_w)
	if BeaconWorld.perf:
		print("WORLD 준비 보냄 %.3f" % Time.get_unix_time_from_system())
	_send({"type": "world_ready", "seq": world_seq})        # 백엔드: 이제 엔진 출발

func _set_main_env() -> void:
	main_cam.environment = null if show["env_view"] else neutral_env

# ================================================================== 상태
func _on_state(m: Dictionary, bin: PackedByteArray) -> void:
	if panel_mat != null and m.has("isp"):
		var ip: Dictionary = m["isp"]
		panel_mat.set_shader_parameter("isp_on", bool(ip.get("on", false)))
		var g: float = float(ip.get("gain", 1.0))
		var wb: Array = ip.get("wb", [1.0, 1.0, 1.0])
		panel_mat.set_shader_parameter("isp_gain", Vector3(g * float(wb[0]), g * float(wb[1]), g * float(wb[2])))
		panel_mat.set_shader_parameter("isp_contrast", float(ip.get("contrast", 1.0)))
		panel_mat.set_shader_parameter("isp_sat", float(ip.get("sat", 1.0)))
		panel_mat.set_shader_parameter("isp_vig", float(ip.get("vignette", 0.0)))
	if int(m["world"]) != world_seq or world == null:
		return
	st = m
	robot_T = BeaconWorld.xf(m["robot"])
	world.set_robot(m["robot"], m.get("links"))
	world.set_beacon_lights(m.get("lights"))
	if m.get("radar_T") != null:
		fan_local = BeaconWorld.xf(m["radar_T"])
	var idx := _arr(m, bin, "veh_idx").to_int32_array()
	var T := _arr(m, bin, "veh_T").to_float32_array()
	world.robot_pos = robot_T.origin
	var lamp := _arr(m, bin, "veh_lamp") if m["arrays"].has("veh_lamp") else PackedByteArray()
	var art := _arr(m, bin, "veh_art").to_float32_array() if m["arrays"].has("veh_art") else PackedFloat32Array()
	world.set_vehicles(idx, T, lamp, art, float(m["t"]))
	if sensor_cam:
		sensor_cam.transform = BeaconWorld.xf(m["cam"])
	fan_node.transform = robot_T * fan_local
	_update_scc(idx, T, _arr(m, bin, "veh_flags"), _arr(m, bin, "veh_kmh").to_float32_array())
	_update_gnss(m.get("gnss"))
	lbl_beacon.position = robot_T.origin + Vector3(0, 1.8, 0)
	var fwd_now := robot_T.basis.x
	var h_now := atan2(fwd_now.z, -fwd_now.x)
	if follow:
		orbit["target"] = robot_T.origin + Vector3(0, 0.5, 0)
		if robot_h_prev != INF:                 # 추적 시점: 비콘이 도는 만큼 보는 방향도 같이 돎 (곡선에서 벽 바깥으로 밀려나지 않게)
			orbit["yaw"] = float(orbit["yaw"]) + wrapf(h_now - robot_h_prev, -PI, PI)
	robot_h_prev = h_now
	_update_ui()

# ================================================================== 오버레이
func _pt_mat(size: float, alpha := false) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	m.vertex_color_use_as_albedo = true
	m.use_point_size = true
	m.point_size = size
	m.disable_fog = true
	if alpha:
		m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	return m

func _line_mat(alpha := false) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	m.vertex_color_use_as_albedo = true
	m.disable_fog = true
	if alpha:
		m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	return m

func _prim_mesh(prim: int, p: PackedVector3Array, c: PackedColorArray) -> ArrayMesh:
	var mesh := ArrayMesh.new()
	if p.size() == 0:
		return mesh
	var arr := []
	arr.resize(Mesh.ARRAY_MAX)
	arr[Mesh.ARRAY_VERTEX] = p
	arr[Mesh.ARRAY_COLOR] = c
	mesh.add_surface_from_arrays(prim, arr)
	return mesh

func _mi(mat: Material, parent: Node = null) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	mi.material_override = mat
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	mi.layers = 4                         # 레이어 3: 센서 카메라에는 안 보임
	(parent if parent else self).add_child(mi)
	return mi

func _build_overlays() -> void:
	for k in ["pandar", "tele"]:
		pc_nodes[k] = _mi(_pt_mat(2.0))
	radar_pts = _mi(_pt_mat(7.0))
	var bm := BoxMesh.new()
	bm.size = Vector3.ONE
	var fill := StandardMaterial3D.new()
	fill.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	fill.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	fill.albedo_color = Color(1.0, 0.45, 0.0, 0.45)
	fill.disable_fog = true
	fill.cull_mode = BaseMaterial3D.CULL_DISABLED
	bm.material = fill
	radar_boxes = MultiMeshInstance3D.new()
	radar_boxes.layers = 4
	radar_boxes.multimesh = MultiMesh.new()
	radar_boxes.multimesh.transform_format = MultiMesh.TRANSFORM_3D
	radar_boxes.multimesh.mesh = bm
	add_child(radar_boxes)
	# 상자 모서리 (단위 정육면체 선)
	var ep := PackedVector3Array()
	var cs := [Vector3(-.5, -.5, -.5), Vector3(.5, -.5, -.5), Vector3(.5, .5, -.5), Vector3(-.5, .5, -.5),
		Vector3(-.5, -.5, .5), Vector3(.5, -.5, .5), Vector3(.5, .5, .5), Vector3(-.5, .5, .5)]
	for e in [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]]:
		ep.append(cs[e[0]])
		ep.append(cs[e[1]])
	var ec := PackedColorArray()
	ec.resize(ep.size())
	ec.fill(Color(1.0, 0.55, 0.1))
	var em := _prim_mesh(Mesh.PRIMITIVE_LINES, ep, ec)
	em.surface_set_material(0, _line_mat())
	radar_edges = MultiMeshInstance3D.new()
	radar_edges.layers = 4
	radar_edges.multimesh = MultiMesh.new()
	radar_edges.multimesh.transform_format = MultiMesh.TRANSFORM_3D
	radar_edges.multimesh.mesh = em
	add_child(radar_edges)
	fan_node = Node3D.new()
	add_child(fan_node)
	gnss_mesh = _mi(_line_mat())
	trail_mesh = _mi(_pt_mat(3.0))
	scc_mesh = _mi(_pt_mat(9.0))
	scc_lines = _mi(_line_mat())
	lane_mesh = _mi(_line_mat())
	acc_mesh = _mi(_line_mat())
	lbl_acc = _label3d("사고 현장", K.AMBER)
	lbl_beacon = _label3d("비콘", K.WARN)
	for i in range(24):
		var l := _label3d("", K.SCC)
		l.visible = false
		veh_lbls.append(l)

## 레이더 감지 범위 면 (레이더 좌표 → fan_node 아래, 매 상태마다 비콘 자세로 옮김)
func _build_fan(tri: PackedVector3Array, col: PackedColorArray, edge: PackedVector3Array) -> void:
	for c in fan_node.get_children():
		c.queue_free()
	var fm := _line_mat(true)
	fm.cull_mode = BaseMaterial3D.CULL_DISABLED
	fm.albedo_color = Color(1, 1, 1, 0.55)
	var f := _mi(fm, fan_node)
	f.mesh = _prim_mesh(Mesh.PRIMITIVE_TRIANGLES, tri, col)
	var ec := PackedColorArray()
	ec.resize(edge.size())
	ec.fill(Color(1.0, 0.40, 0.40, 0.8))
	var e := _mi(_line_mat(true), fan_node)
	e.mesh = _prim_mesh(Mesh.PRIMITIVE_LINES, edge, ec)

func _label3d(text: String, col: Color) -> Label3D:
	var l := Label3D.new()
	l.text = "●  " + text
	l.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	l.no_depth_test = true
	l.fixed_size = true
	l.pixel_size = 0.0006
	l.font_size = 24
	l.outline_size = 10
	l.modulate = col
	l.outline_modulate = Color(0.05, 0.06, 0.08, 0.85)
	l.layers = 4
	add_child(l)
	return l

func _on_pc(m: Dictionary, bin: PackedByteArray) -> void:
	var name: String = m["name"]
	if not pc_nodes.has(name):
		return
	var xyz := _arr(m, bin, "xyz").to_vector3_array()
	var col := _arr(m, bin, "col").to_color_array()
	if name == "pandar":
		pandar_last = {"xyz": xyz, "col": col, "col2": _arr(m, bin, "col2").to_color_array()}
		_show_pandar()
		return
	pc_nodes[name].mesh = _prim_mesh(Mesh.PRIMITIVE_POINTS, xyz, col)

func _show_pandar() -> void:
	if pandar_last.is_empty():
		return
	pc_nodes["pandar"].mesh = _prim_mesh(Mesh.PRIMITIVE_POINTS, pandar_last["xyz"],
		pandar_last["col2"] if pandar_color == 1 else pandar_last["col"])

func _on_radar(m: Dictionary, bin: PackedByteArray) -> void:
	var xyz := _arr(m, bin, "xyz").to_vector3_array()
	var c := PackedColorArray()
	c.resize(xyz.size())
	c.fill(Color(1.0, 0.15, 0.15))
	radar_pts.mesh = _prim_mesh(Mesh.PRIMITIVE_POINTS, xyz, c)
	var b := _arr(m, bin, "boxes").to_float32_array()
	var n := b.size() / 12
	for mm in [radar_boxes.multimesh, radar_edges.multimesh]:
		mm.instance_count = n
		for k in range(n):
			mm.set_instance_transform(k, BeaconWorld.xf_at(b, k))

func _update_gnss(g) -> void:
	if g == null or typeof(g) != TYPE_DICTIONARY:
		gnss_mesh.mesh = null
		return
	var col := Color(g["color"][0], g["color"][1], g["color"][2])
	var p := Vector3(g["xyz"][0], g["xyz"][1], g["xyz"][2])
	if float(g["t"]) != last_gnss_t:
		last_gnss_t = float(g["t"])
		if g["valid"]:
			gnss_trail.append(p + Vector3(0, 0.1, 0))
			gnss_trail_col.append(col)
		truth_trail.append(Vector3(g["truth"][0], g["truth"][1] + 0.1, g["truth"][2]))
		if gnss_trail.size() > 600:
			gnss_trail = gnss_trail.slice(gnss_trail.size() - 600)
			gnss_trail_col = gnss_trail_col.slice(gnss_trail_col.size() - 600)
		if truth_trail.size() > 600:
			truth_trail = truth_trail.slice(truth_trail.size() - 600)
		var tp := truth_trail + gnss_trail
		var tc := PackedColorArray()
		tc.resize(truth_trail.size())
		tc.fill(Color(1, 1, 1, 0.6))
		trail_mesh.mesh = _prim_mesh(Mesh.PRIMITIVE_POINTS, tp, tc + gnss_trail_col)
	if not g["valid"]:
		gnss_mesh.mesh = null
		return
	var r := maxf(float(g["hacc"]) * 3.0, 0.3)
	var pts := PackedVector3Array()
	for k in range(32):
		var a0 := TAU * k / 32.0
		var a1 := TAU * (k + 1) / 32.0
		pts.append(p + Vector3(r * cos(a0), 0.15, -r * sin(a0)))
		pts.append(p + Vector3(r * cos(a1), 0.15, -r * sin(a1)))
	pts.append(p)
	pts.append(p + Vector3(0, 3, 0))
	var cs := PackedColorArray()
	cs.resize(pts.size())
	cs.fill(col)
	gnss_mesh.mesh = _prim_mesh(Mesh.PRIMITIVE_LINES, pts, cs)

## SCC·운전자 상태 점 + SCC 추종 선 + 차량 이름표 (추돌 / SCC 추종 속도)
func _update_scc(idx: PackedInt32Array, T: PackedFloat32Array, fl: PackedByteArray, kmh: PackedFloat32Array) -> void:
	var pts := PackedVector3Array()
	var cols := PackedColorArray()
	var lines := PackedVector3Array()
	var bpos := robot_T.origin + Vector3(0, 0.5, 0)
	var nl := 0
	var lbl_on: bool = show["labels"] and show["vehicles"]
	for k in range(idx.size()):
		var f := fl[k]
		var tr := BeaconWorld.xf_at(T, k)
		var d: Array = veh_dims[idx[k]]
		# 이름표: 비콘 300 m 안
		if lbl_on and nl < veh_lbls.size() and (f & 3) and tr.origin.distance_to(robot_T.origin) < 300.0:
			var l: Label3D = veh_lbls[nl]
			nl += 1
			var crashed := (f & 1) != 0
			l.text = "●  " + ("추돌" if crashed else "SCC 추종 %.0f km/h" % kmh[k])
			l.modulate = K.DANGER if crashed else K.SCC
			l.position = tr.origin + tr.basis.y * (float(d[2]) + 1.4)
			l.visible = true
		if not (f & 16):
			continue
		var col: Color
		if f & 1:
			col = K.DANGER
		elif f & 2:
			col = K.SCC
		elif f & 4:
			col = K.WARN
		elif f & 8:
			col = K.TEAL
		else:
			continue
		pts.append(tr.origin + tr.basis.y * (float(d[2]) + 0.6))
		cols.append(col)
		if f & 2:
			lines.append(tr.origin + tr.basis.x * (float(d[0]) / 2.0) + tr.basis.y * 0.8)
			lines.append(bpos)
	for i in range(nl, veh_lbls.size()):
		veh_lbls[i].visible = false
	scc_mesh.mesh = _prim_mesh(Mesh.PRIMITIVE_POINTS, pts, cols)
	var lc := PackedColorArray()
	lc.resize(lines.size())
	lc.fill(K.SCC)
	scc_lines.mesh = _prim_mesh(Mesh.PRIMITIVE_LINES, lines, lc)

# ================================================================== 카메라 (센서)
func _setup_sensor_camera(c: Dictionary) -> void:
	sensor_sv = SubViewport.new()
	sensor_sv.size = Vector2i(int(c["wr"]), int(c["hr"]))
	sensor_sv.msaa_3d = Viewport.MSAA_4X
	sensor_sv.render_target_update_mode = SubViewport.UPDATE_DISABLED
	add_child(sensor_sv)
	sensor_cam = Camera3D.new()
	sensor_cam.keep_aspect = Camera3D.KEEP_HEIGHT
	sensor_cam.fov = float(c["vfov"])
	sensor_cam.near = 0.1
	sensor_cam.far = 3000.0
	sensor_cam.cull_mask = SENSOR_MASK
	sensor_cam.current = true
	sensor_sv.add_child(sensor_cam)
	# 정답 라벨 카메라: 같은 크기·시야, 라벨 레이어만, 계단 현상 없이 (MSAA 끔), 조명·안개·후처리 없음
	label_sv = SubViewport.new()
	label_sv.size = sensor_sv.size
	label_sv.msaa_3d = Viewport.MSAA_DISABLED
	label_sv.screen_space_aa = Viewport.SCREEN_SPACE_AA_DISABLED
	label_sv.render_target_update_mode = SubViewport.UPDATE_DISABLED
	add_child(label_sv)
	label_cam = Camera3D.new()
	label_cam.keep_aspect = Camera3D.KEEP_HEIGHT
	label_cam.fov = sensor_cam.fov
	label_cam.near = sensor_cam.near
	label_cam.far = sensor_cam.far
	label_cam.cull_mask = BeaconWorld.LABEL_LAYER
	var le := Environment.new()
	le.background_mode = Environment.BG_COLOR
	le.background_color = Color.BLACK               # 하늘 = 0
	le.tonemap_mode = Environment.TONE_MAPPER_LINEAR
	le.ambient_light_source = Environment.AMBIENT_SOURCE_DISABLED
	label_cam.environment = le
	label_cam.current = true
	label_sv.add_child(label_cam)
	var tr: TextureRect = cam_panel.get_node("v/img")
	tr.texture = sensor_sv.get_texture()
	# 렌즈 왜곡 (ROS 로 나가는 영상과 같은 모습): 출력 화소마다 렌더 영상 UV 를 담은 맵으로 다시 샘플
	var dm: String = hello.get("distort_map", "")
	if dm != "" and FileAccess.file_exists(dm):
		var w := int(c["width"])
		var h := int(c["height"])
		var img := Image.create_from_data(w, h, false, Image.FORMAT_RGF, FileAccess.get_file_as_bytes(dm))
		var sh := Shader.new()
		sh.code = """shader_type canvas_item;
uniform sampler2D uvmap : filter_nearest;
uniform sampler2D labels : filter_nearest;
uniform bool show_labels = false;
uniform vec3 palette[16];
uniform bool isp_on = false;          // 카메라 영상 처리 (백엔드 ISP 의 노출·화이트밸런스·대비·채도·비네팅을 화면에도)
uniform vec3 isp_gain = vec3(1.0);
uniform float isp_contrast = 1.0;
uniform float isp_sat = 1.0;
uniform float isp_vig = 0.0;
void fragment() {
	vec2 uv = texture(uvmap, UV).rg;
	bool inside = uv.x >= 0.0 && uv.x <= 1.0 && uv.y >= 0.0 && uv.y <= 1.0;
	vec3 c = texture(TEXTURE, uv).rgb;
	if (isp_on) {
		vec2 d = UV - vec2(0.5);
		vec3 lin = c * c * isp_gain * (1.0 - isp_vig * 2.0 * dot(d, d));
		c = sqrt(clamp(lin, 0.0, 1.0));
		c = clamp(0.5 + (c - 0.5) * isp_contrast, 0.0, 1.0);
		float y = dot(c, vec3(0.299, 0.587, 0.114));
		c = clamp(mix(vec3(y), c, isp_sat), 0.0, 1.0);
	}
	if (show_labels) {
		int id = clamp(int(round(texture(labels, uv).r * 255.0 / 20.0)), 0, 15);
		c = palette[id];
	}
	COLOR = inside ? vec4(c, 1.0) : vec4(0.0, 0.0, 0.0, 1.0);
}"""
		var mat := ShaderMaterial.new()
		mat.shader = sh
		mat.set_shader_parameter("uvmap", ImageTexture.create_from_image(img))
		mat.set_shader_parameter("labels", label_sv.get_texture())
		var pal := PackedVector3Array()
		pal.resize(16)
		var lc: Array = hello.get("label_colors", [])
		for i in range(mini(lc.size(), 16)):
			pal[i] = Vector3(lc[i][0], lc[i][1], lc[i][2])
		mat.set_shader_parameter("palette", pal)
		tr.material = mat
		panel_mat = mat
		tr.stretch_mode = TextureRect.STRETCH_SCALE
		tr.custom_minimum_size = Vector2(500, 500.0 * h / w)
	cam_panel.get_node("v/h/info").text = "%d×%d · %.0f Hz · HFOV %.0f°" % [int(c["width"]), int(c["height"]),
		float(c["rate_hz"]), float(c["hfov"])]

func _capture_for_ros(m: Dictionary) -> void:
	if sensor_sv == null or cam_busy:
		return
	cam_busy = true
	BeaconWorld.follow_weather(rain_sensor, sensor_cam)
	sensor_sv.render_target_update_mode = SubViewport.UPDATE_ONCE
	var want_labels: bool = m.get("label_path", "") != ""
	if want_labels:
		label_cam.transform = sensor_cam.transform
		label_sv.render_target_update_mode = SubViewport.UPDATE_ONCE
	await RenderingServer.frame_post_draw
	var img := sensor_sv.get_texture().get_image()
	img.convert(Image.FORMAT_RGB8)
	var f := FileAccess.open(m["path"], FileAccess.WRITE)
	if f:
		f.store_buffer(img.get_data())
		f.close()
		if want_labels:                     # 정답 라벨: R 채널만 (라벨 번호 x 20)
			var li := label_sv.get_texture().get_image()
			li.convert(Image.FORMAT_R8)
			var lf := FileAccess.open(m["label_path"], FileAccess.WRITE)
			if lf:
				lf.store_buffer(li.get_data())
				lf.close()
		_send({"type": "cam_done", "seq": m["seq"], "w": img.get_width(), "h": img.get_height(), "labels": want_labels})
	cam_busy = false

# ================================================================== 시점 / 입력
func _preset(name: String) -> void:
	if name == "beacon":
		follow = true
		var fwd := robot_T.basis.x
		orbit["target"] = robot_T.origin + Vector3(0, 0.5, 0)
		orbit["dist"] = 22.0
		orbit["pitch"] = deg_to_rad(18)
		orbit["yaw"] = atan2(fwd.z, -fwd.x) + 0.35
	elif name == "overview" and world_msg.has("bounds"):
		follow = false
		var b: Array = world_msg["bounds"]
		var lo := Vector3(b[0][0], b[0][1], b[0][2])
		var hi := Vector3(b[1][0], b[1][1], b[1][2])
		orbit["target"] = (lo + hi) / 2.0
		orbit["dist"] = maxf(hi.x - lo.x, hi.z - lo.z) * 0.9
		orbit["pitch"] = deg_to_rad(70)
		orbit["yaw"] = deg_to_rad(-90)
	elif name == "tunnel" and world_msg.get("tunnels", []).size() == 0:
		sidebar.add_log(Time.get_time_string_from_system() + " 터널 없음")
	elif name == "tunnel" and world_msg.get("tunnels", []).size() > 0:
		follow = false
		var t: Array = world_msg["tunnels"][0]
		orbit["target"] = Vector3(t[0], t[1], t[2])
		orbit["dist"] = 70.0
		orbit["pitch"] = deg_to_rad(20)
	sidebar.set_widget("view.follow", follow)

func _set_follow(on: bool) -> void:
	follow = on
	sidebar.set_widget("view.follow", follow)

func _input(ev: InputEvent) -> void:
	if not (ev is InputEventKey and ev.pressed and not ev.echo):
		return
	var kk := ev as InputEventKey
	if kk.ctrl_pressed and kk.physical_keycode == KEY_K:
		get_viewport().set_input_as_handled()
		if ux.pal.visible:
			ux.close_palette()
		else:
			_open_palette()
	elif kk.ctrl_pressed and kk.physical_keycode == KEY_F and not start_ui.visible:
		get_viewport().set_input_as_handled()
		if not sidebar_open:
			_set_sidebar(true)
		sidebar.focus_search()
	elif kk.ctrl_pressed and kk.physical_keycode == KEY_B and not start_ui.visible:
		get_viewport().set_input_as_handled()
		_set_sidebar(not sidebar_open)
	elif kk.physical_keycode == KEY_ESCAPE and sidebar.search.has_focus():
		sidebar.search.text = ""
		sidebar._on_search("")
		sidebar.search.release_focus()

## 사이드바 접기·펴기: 옆으로 미끄러짐
func _set_sidebar(on: bool) -> void:
	sidebar_open = on
	var t := FX.tw(sidebar, true)
	if on:
		sidebar.visible = true
		t.tween_property(sidebar, "position:x", 0.0, FX.d(FX.DUR_L))
		t.tween_property(sidebar, "modulate:a", 1.0, FX.d(FX.DUR_M))
	else:
		t.tween_property(sidebar, "position:x", -Sidebar.WIDTH, FX.d(FX.DUR_L))
		t.tween_property(sidebar, "modulate:a", 0.0, FX.d(FX.DUR_L))
		t.chain().tween_callback(func(): sidebar.visible = false)

func _set_dash(on: bool) -> void:
	if on:
		FX.fade_in(dash_panel, FX.DUR_M)
	else:
		FX.fade_out(dash_panel, FX.DUR_M)

## 명령 팔레트 항목: 동작 · 시점 · 탭 이동 · 빠른 프리셋 · 설정 (검색어로 거름)
func _palette_items() -> Array:
	var it: Array = []
	var A := func(label: String, hint: String, icon: int, f: Callable): it.append({"label": label, "hint": hint, "icon": icon, "cmd": f})
	A.call("재생 / 일시정지", "Space", K.I_PLAY, _toggle_pause)
	A.call("시나리오 재시작", "R", K.I_ROTATE, func(): _on_action("restart"))
	A.call("맵 재생성", "G", K.I_MAP, func(): _on_action("regen_map"))
	A.call("수동 스폰", "N · 교통 탭 설정", K.I_CAR, func(): _on_action("spawn"))
	A.call("수동 스폰 차량 지우기", "", K.I_XMARK, func(): _on_action("spawn_clear"))
	A.call("저장 + 맵 검증", "저장 탭", K.I_FILE, func(): _on_action("export"))
	A.call("센서타워 펴기 / 접기", "U", K.I_TOWER, func(): _on_action("mast"))
	A.call("경광등 켜기 / 끄기", "L", K.I_WARN, func(): _on_action("light_warning"))
	A.call("서치라이트 켜기 / 끄기", "K", K.I_BULB, func(): _on_action("light_search"))
	A.call("시점: 비콘", "1", K.I_CAMERA, func(): _preset("beacon"))
	A.call("시점: 전체", "2", K.I_CAMERA, func(): _preset("overview"))
	A.call("시점: 터널", "3", K.I_CAMERA, func(): _preset("tunnel"))
	A.call("비콘 따라가기", "F", K.I_BULLSEYE, func(): _set_follow(not follow))
	A.call("사이드바 접기 / 펴기", "Ctrl+B", K.I_LIST, func(): _set_sidebar(not sidebar_open))
	A.call("움직임 줄이기 켜기 / 끄기", "보기 탭", K.I_SLIDERS, func(): _on_edit("view.reduce_motion", not K.reduce_motion))
	A.call("처음 사용 안내", "", K.I_INFO, func(): _on_action("onboarding"))
	A.call("조작 도움말", "F1", K.I_QUESTION, func(): help_layer.visible = true)
	A.call("시작 화면 (모드 변경)", "", K.I_HOUSE, func(): _on_action("home"))
	for i in range(sidebar.tab_btns.size()):
		var idx := i
		A.call("탭: " + sidebar.tab_btns[i].text.split("  ")[-1], "사이드바", K.I_CHEV_R, func():
			if not sidebar_open:
				_set_sidebar(true)
			sidebar.select_tab(idx))
	var q: Array = sidebar.vals.get("quick", [])
	for i in range(q.size()):
		var idx := i
		A.call("빠른 프리셋: " + str(q[i]), "되돌리기 가능", K.I_FLAG, func(): _on_action("quick", idx))
	for e in sidebar.form.index:
		var ee: Dictionary = e
		A.call("설정: " + str(e["label"]), str(e["key"]), K.I_SLIDERS, func():
			if not sidebar_open:
				_set_sidebar(true)
			sidebar.form.reveal(ee))
	return it

func _open_palette() -> void:
	ux.open_palette(_palette_items)

func _unhandled_input(ev: InputEvent) -> void:
	if ev is InputEventMouseButton and ev.pressed:
		get_viewport().gui_release_focus()
	if start_ui.visible or result_dlg.visible:
		if result_dlg.visible and ev is InputEventKey and ev.pressed and (ev as InputEventKey).physical_keycode == KEY_ESCAPE:
			result_dlg.visible = false
		return
	if help_layer.visible:
		if ev is InputEventKey and ev.pressed and (ev as InputEventKey).physical_keycode in [KEY_ESCAPE, KEY_F1]:
			help_layer.visible = false
		return
	if ev is InputEventMouseMotion:
		var mm := ev as InputEventMouseMotion
		var d := mm.relative
		if mm.button_mask & MOUSE_BUTTON_MASK_LEFT:
			orbit["yaw"] -= d.x * 0.005
			orbit["pitch"] = clampf(orbit["pitch"] + d.y * 0.005, deg_to_rad(2), deg_to_rad(89))
		elif mm.button_mask & (MOUSE_BUTTON_MASK_RIGHT | MOUSE_BUTTON_MASK_MIDDLE):
			_set_follow(false)
			var k: float = orbit["dist"] * 0.0015
			var y: float = orbit["yaw"]
			var fwd := Vector3(cos(y), 0, -sin(y))
			var right := Vector3(sin(y), 0, cos(y))
			orbit["target"] += (right * d.x - fwd * d.y) * k
	elif ev is InputEventMouseButton and ev.pressed:
		var mb := ev as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_WHEEL_UP:
			orbit["dist"] = clampf(orbit["dist"] * 0.88, 2.0, 8000.0)
		elif mb.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			orbit["dist"] = clampf(orbit["dist"] / 0.88, 2.0, 8000.0)
	elif ev is InputEventKey and ev.pressed and not ev.echo:
		match (ev as InputEventKey).physical_keycode:
			KEY_SPACE:
				_toggle_pause()
			KEY_R:
				_on_action("restart")
			KEY_G:
				_on_action("regen_map")
			KEY_F:
				_set_follow(not follow)
			KEY_1:
				_preset("beacon")
			KEY_2:
				_preset("overview")
			KEY_3:
				_preset("tunnel")
			KEY_U:
				_on_action("mast")
			KEY_L:
				_on_action("light_warning")
			KEY_K:
				_on_action("light_search")
			KEY_N:
				_on_action("spawn")
			KEY_F1:
				help_layer.visible = true

## 방향키: 단위 명령(-1~1)을 보내고 백엔드가 방향키 속도·회전 설정을 곱한다
func _drive(dt: float) -> void:
	if get_viewport().gui_get_focus_owner() != null or help_layer.visible or start_ui.visible or result_dlg.visible:
		return
	var v := 0.0
	var w := 0.0
	if Input.is_physical_key_pressed(KEY_UP):
		v += 1.0
	if Input.is_physical_key_pressed(KEY_DOWN):
		v -= 1.0
	if Input.is_physical_key_pressed(KEY_LEFT):
		w += 1.0
	if Input.is_physical_key_pressed(KEY_RIGHT):
		w -= 1.0
	drive_t += dt
	if (v != 0.0 or w != 0.0) and drive_t > 0.05:
		drive_t = 0.0
		_send({"type": "drive", "v": v, "w": w})

func _toggle_pause() -> void:
	_send({"type": "pause", "value": not st.get("paused", false)})

func _process(dt: float) -> void:
	if BeaconWorld.perf and dt > 0.25:
		print("SLOW frame %.0f ms at %.3f" % [dt * 1000, Time.get_unix_time_from_system()])
	var t_net := Time.get_ticks_msec()
	_net()
	if BeaconWorld.perf and Time.get_ticks_msec() - t_net > 100:
		print("SLOW net %d ms" % (Time.get_ticks_msec() - t_net))
	_drive(dt)
	perf_t += dt
	if perf_t > 2.0:
		perf_t = 0.0
		_send({"type": "perf", "fps": Engine.get_frames_per_second()})
	_layout()
	var y: float = orbit["yaw"]
	var p: float = orbit["pitch"]
	var dir := Vector3(cos(p) * cos(y), sin(p), -cos(p) * sin(y))
	var tgt: Vector3 = orbit["target"]
	main_cam.look_at_from_position(tgt + dir * float(orbit["dist"]), tgt, Vector3.UP)
	var in_tun: bool = st.get("in_tunnel", false) and show["auto_roof"]
	var mask := 1 | (0 if shot_clean == "all" else 4)
	if not in_tun:
		mask |= (2 if show["tunnel"] else 0) | (8 if show["terrain"] else 0)
	mask |= (16 if show["vehicles"] else 0) | (32 if show["robot"] else 0)
	main_cam.cull_mask = mask
	BeaconWorld.follow_weather(rain_main, main_cam)
	for k in ["pandar", "tele"]:
		pc_nodes[k].visible = show[k]
	radar_pts.visible = show["radar"]
	radar_boxes.visible = show["radar"]
	radar_edges.visible = show["radar"]
	fan_node.visible = show["radar_fov"] and world != null
	gnss_mesh.visible = show["gnss"]
	trail_mesh.visible = show["gnss"]
	lane_mesh.visible = show["lanelet"]
	acc_mesh.visible = show["markers"]
	lbl_acc.visible = show["labels"] and show["markers"] and world != null
	lbl_beacon.visible = show["labels"] and world != null
	scc_mesh.visible = show["scc"]
	scc_lines.visible = show["scc"]
	# 카메라 패널: 카메라 주기(실시간 기준)마다 한 번 렌더
	cam_panel.visible = show["camera"] and sensor_sv != null and world != null and not start_ui.visible
	if cam_panel.visible and not cam_busy:
		cam_next -= dt
		if cam_next <= 0.0:
			cam_next = 1.0 / float(hello.get("camera", {}).get("rate_hz", 10.0))
			BeaconWorld.follow_weather(rain_sensor, sensor_cam)
			sensor_sv.render_target_update_mode = SubViewport.UPDATE_ONCE
			if show_labels:
				label_cam.transform = sensor_cam.transform
				label_sv.render_target_update_mode = SubViewport.UPDATE_ONCE
	if shot_path != "" and world != null and not st.is_empty():
		if shot_at < 0:
			shot_at = Time.get_ticks_msec() / 1000.0 + float(args.get("shot-delay", "8"))
		elif Time.get_ticks_msec() / 1000.0 > shot_at:
			var path := shot_path
			shot_path = ""
			if args.has("shot-tab"):
				sidebar.select_tab(int(args["shot-tab"]))
			if args.has("shot-help"):
				help_layer.visible = true
			if args.has("shot-orbit"):            # 거리,피치°,방향° (비콘 기준, 방향 0 = 정면)
				var o: PackedStringArray = str(args["shot-orbit"]).split(",")
				var fwd := robot_T.basis.x
				follow = true
				orbit["target"] = robot_T.origin + Vector3(0, 0.4, 0)
				orbit["dist"] = float(o[0])
				orbit["pitch"] = deg_to_rad(float(o[1]))
				orbit["yaw"] = atan2(fwd.z, -fwd.x) + deg_to_rad(float(o[2]))
				await get_tree().create_timer(0.6).timeout
			if args.has("shot-show"):             # 캡처 때 켤 표시 (쉼표: pandar,tele,radar …)
				for k in str(args["shot-show"]).split(","):
					show[k] = true
				await get_tree().create_timer(1.5).timeout
			if args.has("shot-clean"):
				shot_clean = str(args["shot-clean"])
				ui.visible = false
			await get_tree().create_timer(0.5).timeout
			if args.has("shot-burst"):            # 프레임 N 장, 간격 초: path 의 .png 앞에 _000 … , 비콘 화면 영역은 .json
				var b: PackedStringArray = str(args["shot-burst"]).split(",")
				var boxes := []
				for i in range(int(b[0])):
					await RenderingServer.frame_post_draw
					get_viewport().get_texture().get_image().save_png(path.replace(".png", "_%03d.png" % i))
					boxes.append(_robot_box())
					await get_tree().create_timer(float(b[1])).timeout
				var f := FileAccess.open(path.replace(".png", ".json"), FileAccess.WRITE)
				f.store_string(JSON.stringify(boxes))
				f.close()
			else:
				await RenderingServer.frame_post_draw
				get_viewport().get_texture().get_image().save_png(path)
				var f := FileAccess.open(path.replace(".png", ".json"), FileAccess.WRITE)
				f.store_string(JSON.stringify([_robot_box()]))
				f.close()
			_send({"type": "quit"})
			get_tree().quit()

## 비콘(로봇 메시) 이 화면에 차지하는 사각형 [x0, y0, x1, y1] (화소), 안 보이면 []
func _robot_box() -> Array:
	if world == null or world.robot == null:
		return []
	var lo := Vector2(1e9, 1e9)
	var hi := Vector2(-1e9, -1e9)
	var n := 0
	for mi in world.robot.find_children("*", "MeshInstance3D", true, false):
		var m := mi as MeshInstance3D
		if not m.is_visible_in_tree():
			continue
		var bb: AABB = m.get_aabb()
		for k in range(8):
			var wp: Vector3 = m.global_transform * bb.get_endpoint(k)
			if main_cam.is_position_behind(wp):
				continue
			var sp := main_cam.unproject_position(wp)
			lo = lo.min(sp)
			hi = hi.max(sp)
			n += 1
	return [] if n == 0 else [lo.x, lo.y, hi.x, hi.y]

## 사이드바 오른쪽 영역 기준으로 재생 바 가운데 정렬, 패널이 사이드바를 가리지 않게
func _layout() -> void:
	var vs := get_viewport().get_visible_rect().size
	if vs.x < 1250 and not auto_collapsed and sidebar_open:        # 좁은 창: 사이드바 자동 접기 (한 번)
		auto_collapsed = true
		_set_sidebar(false)
	var sw: float = Sidebar.WIDTH * sidebar.scale.x if sidebar.visible else 0.0
	ux.left = sw
	sidebar.size = Vector2(Sidebar.WIDTH, vs.y)
	playbar.size = Vector2.ZERO
	var avail := vs.x - sw - 24
	var ps := minf(1.0, avail / maxf(playbar.size.x, 1.0))   # 좁으면 재생 바를 줄여 한 줄에 다 보이게
	playbar.scale = Vector2(ps, ps)
	playbar.position = Vector2(maxf(sw + (vs.x - sw - playbar.size.x * ps) / 2.0, sw + 8), 12)
	dash_panel.size = Vector2(dash_panel.custom_minimum_size.x, 0)
	dash_panel.position = Vector2(vs.x - dash_panel.size.x - 12, playbar.position.y + playbar.size.y * ps + 12)
	cam_panel.position = Vector2(maxf(vs.x - cam_panel.size.x - 12, sw + 12), vs.y - cam_panel.size.y - 12)
	loading.position = Vector2(sw + (vs.x - sw - loading.size.x) / 2.0, vs.y / 2.0)

# ================================================================== UI
func _load_fonts(fonts: Dictionary, icons: String) -> void:
	if font_body != null and font_body.get_meta("src", "") == str(fonts.get("Medium", "")):
		return                                   # 실행 인자로 이미 읽음
	var fa := FontFile.new()
	fa.load_dynamic_font(icons)
	font_body = FontFile.new()
	font_body.load_dynamic_font(fonts["Medium"])
	font_body.set_meta("src", str(fonts["Medium"]))
	font_body.fallbacks = [fa]
	font_bold = FontFile.new()
	font_bold.load_dynamic_font(fonts["Bold"])
	font_bold.fallbacks = [fa]
	ui.theme.default_font = font_body
	for l in [lbl_acc, lbl_beacon] + veh_lbls:
		l.font = font_bold
	for k in dash:
		if dash[k] is Label and dash[k].get_meta("big", false):
			dash[k].add_theme_font_override("font", font_bold)
	sidebar.set_fonts(font_bold)
	start_ui.set_fonts(font_bold)
	result_dlg.font_bold = font_bold
	_apply_bold(help_layer)

func _apply_bold(n: Node) -> void:
	for c in n.get_children():
		if c is Label and c.get_meta("bold", false):
			c.add_theme_font_override("font", font_bold)
		_apply_bold(c)

func _build_ui() -> void:
	var layer := CanvasLayer.new()
	add_child(layer)
	ui = Control.new()
	ui.set_anchors_preset(Control.PRESET_FULL_RECT)
	ui.mouse_filter = Control.MOUSE_FILTER_IGNORE
	layer.add_child(ui)
	ui.theme = K.make_theme()
	sidebar = Sidebar.new()
	sidebar.edited.connect(_on_edit)
	sidebar.action.connect(_on_action)
	ui.add_child(sidebar)
	_build_playbar()
	_build_dashboard()
	_build_camera_panel()
	loading = K.label("백엔드 연결 중...", K.MUTED, 22)
	ui.add_child(loading)
	_build_help()
	start_ui = StartScreen.new()
	start_ui.visible = false                     # 백엔드가 첫 화면 정보를 보내면 표시
	start_ui.edited.connect(_on_edit)
	start_ui.action.connect(_on_action)
	ui.add_child(start_ui)
	result_dlg = ResultDialog.new()
	result_dlg.action.connect(_on_action)
	ui.add_child(result_dlg)
	ux = UX.new()
	ux.action.connect(_on_action)
	ui.add_child(ux)
	# 빠른 프리셋 칩 (사이드바 검색창 아래)
	quick_box = HFlowContainer.new()
	quick_box.add_theme_constant_override("h_separation", 4)
	quick_box.add_theme_constant_override("v_separation", 4)
	var sv: VBoxContainer = sidebar.search.get_parent()
	sv.add_child(quick_box)
	sv.move_child(quick_box, sidebar.search.get_index() + 1)

func _build_playbar() -> void:
	playbar = PanelContainer.new()
	K.eat_mouse(playbar)
	playbar.add_theme_stylebox_override("panel", K.panel_style(K.BG0, 14, 12))
	ui.add_child(playbar)
	var h := HBoxContainer.new()
	h.add_theme_constant_override("separation", 6)
	playbar.add_child(h)
	side_btn = K.btn(K.ic(K.I_LIST), "사이드바 접기 / 펴기 (Ctrl+B)")
	side_btn.pressed.connect(func(): _set_sidebar(not sidebar_open))
	h.add_child(side_btn)
	live_chip = K.chip("", K.OK)                        # 실행 중 / 일시정지 (점이 숨 쉬듯)
	h.add_child(live_chip)
	btn_pause = K.primary(K.btn(K.ic(K.I_PAUSE), "재생 / 일시정지 (Space)"))
	btn_pause.pressed.connect(_toggle_pause)
	h.add_child(btn_pause)
	for r in [0.5, 1.0, 2.0, 4.0]:
		var b := K.btn("%sx" % (str(r) if r < 1 else str(int(r))), "시뮬레이션 배속", true)
		b.pressed.connect(func(): _send({"type": "rtf", "value": r}))
		b.set_meta("rtf", r)
		speed_btns.append(b)
		h.add_child(b)
	var b1 := K.btn(K.ic(K.I_ROTATE), "시나리오 재시작 (R)")
	b1.pressed.connect(func(): _on_action("restart"))
	h.add_child(b1)
	var b2 := K.btn(K.ic(K.I_MAP), "맵 재생성 (G)")
	b2.pressed.connect(func(): _on_action("regen_map"))
	h.add_child(b2)
	btn_mast = K.btn("", "센서타워 펴기 / 접기 (U) — 상위 제어기는 /beacon/deploy")
	btn_mast.pressed.connect(func(): _on_action("mast"))
	btn_mast.visible = false
	h.add_child(btn_mast)
	lbl_time = K.chip("", K.TEXT)
	lbl_env = K.chip("", K.TEAL)
	lbl_cmd = K.chip("", K.MUTED)
	lbl_cmd.tooltip_text = "비콘 이동 명령 출처: /cmd_vel(상위 제어기) 우선, 없으면 방향키"
	lbl_cmd.mouse_filter = Control.MOUSE_FILTER_PASS
	lbl_ros = K.chip("", K.MUTED)
	lbl_ros.mouse_filter = Control.MOUSE_FILTER_PASS
	for l in [lbl_time, lbl_env, lbl_cmd, lbl_ros]:
		h.add_child(l)
	h.add_child(VSeparator.new())
	for it in [["pandar", K.I_DOT, "P40"], ["tele", K.I_BULLSEYE, "Tele"], ["radar", K.I_WIFI, "레이더"],
			["gnss", K.I_SAT, "GNSS"], ["camera", K.I_CAMERA, ""]]:
		var key: String = it[0]
		var t := K.btn(K.ic(it[1]) + ("  " + it[2] if it[2] != "" else ""), "", true)
		t.button_pressed = show[key]
		t.toggled.connect(func(on): _on_edit("view." + key, on))
		toggles[key] = t
		h.add_child(t)
	apply_btn = K.btn("", "바뀐 조건으로 재시작해서 적용 (R)")
	K.primary(apply_btn)
	apply_btn.visible = false
	apply_btn.pressed.connect(func(): _on_action("restart"))
	h.add_child(apply_btn)
	dash_btn = K.btn(K.ic(K.I_GAUGE), "대시보드 접기 / 펴기", true)
	dash_btn.button_pressed = true
	dash_btn.toggled.connect(func(on): _set_dash(on))
	h.add_child(dash_btn)
	var pb := K.btn(K.ic(K.I_SLIDERS), "명령 팔레트 (Ctrl+K): 모든 명령·설정을 이름으로 찾아 실행")
	pb.pressed.connect(_open_palette)
	h.add_child(pb)
	var hb := K.btn(K.ic(K.I_QUESTION), "조작 도움말 (F1)")
	hb.pressed.connect(func(): help_layer.visible = true)
	h.add_child(hb)

func _kpi(parent: Control, key: String, label: String, col: Color) -> void:
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 0)
	v.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	var a := K.label(label, K.MUTED, 12)
	var b := K.label("-", col, 24)
	b.set_meta("big", true)
	v.add_child(a)
	v.add_child(b)
	parent.add_child(v)
	dash[key] = b

func _build_dashboard() -> void:
	dash_panel = PanelContainer.new()
	dash_panel.custom_minimum_size = Vector2(300, 0)
	ui.add_child(dash_panel)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 6)
	dash_panel.add_child(v)
	K.section(v, K.I_TOWER, "비콘", K.WARN)
	var r1 := HBoxContainer.new()
	v.add_child(r1)
	_kpi(r1, "v", "속도", K.TEXT)
	_kpi(r1, "acc", "사고 현장까지", K.AMBER)
	var dmg := K.chip("", K.DANGER)
	dash["damage"] = dmg
	v.add_child(dmg)
	var mh := HBoxContainer.new()                     # 센서타워: 원형 진행 + 상태
	mh.add_theme_constant_override("separation", 6)
	mh.visible = false
	v.add_child(mh)
	var mr := FX.Ring.new(26, K.OK)
	dash["mast_ring"] = mr
	mh.add_child(mr)
	var mc := K.chip("", K.OK)
	mc.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mc.size_flags_vertical = Control.SIZE_SHRINK_CENTER
	dash["mast"] = mc
	dash["mast_row"] = mh
	mh.add_child(mc)
	var lr := HBoxContainer.new()              # 비콘 조명 켜기/끄기 (눌림 = 켜짐)
	lr.add_theme_constant_override("separation", 6)
	v.add_child(lr)
	btn_warn = K.btn(K.ic(K.I_WARN) + "  경광등", "경광등 켜기 / 끄기 (L) — 상위 제어기는 /beacon/warning_light", true)
	btn_warn.pressed.connect(func(): _on_action("light_warning"))
	btn_warn.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	lr.add_child(btn_warn)
	btn_search = K.btn(K.ic(K.I_BULB) + "  서치라이트", "서치라이트 켜기 / 끄기 (K) — 상위 제어기는 /beacon/searchlight", true)
	btn_search.pressed.connect(func(): _on_action("light_search"))
	btn_search.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	lr.add_child(btn_search)
	var oc := K.label("", K.MUTED, 12)
	oc.tooltip_text = "휠 오도메트리(엔코더 적분, /beacon/wheel_odom)와 실제 위치의 차이 — 미끄럼·스키드 스티어 오차"
	dash["odom"] = oc
	v.add_child(oc)
	var g := K.chip("", K.OK)
	dash["gnss"] = g
	v.add_child(g)
	v.add_child(HSeparator.new())
	K.section(v, K.I_CAR, "접근 차량", K.ACCENT)
	var gr := GridContainer.new()
	gr.columns = 3
	v.add_child(gr)
	for it in [["active", "주행", K.TEXT], ["noticed", "비콘 인지", K.WARN], ["lane_change", "차로변경", K.ACCENT],
			["brake", "감속", K.TEAL], ["scc_lock", "SCC 인식", K.SCC], ["scc_follow", "SCC 추종", K.SCC]]:
		_kpi(gr, it[0], it[1], it[2])
	var cr := K.chip("", K.OK)
	dash["crash"] = cr
	v.add_child(cr)
	legend_box = VBoxContainer.new()
	legend_box.add_theme_constant_override("separation", 2)
	v.add_child(legend_box)
	legend_box.add_child(HSeparator.new())
	legend_box.add_child(K.label(K.ic(K.I_INFO) + "  범례", K.MUTED, 13))
	for it in [[K.TEAL, "SCC 작동 (접근 차량)"], [K.SCC, "SCC가 비콘 추종 (비콘까지 선)"], [K.WARN, "운전자가 비콘 인지"],
			[K.DANGER, "추돌"], [Color(1, 0.3, 0.3), "레이더 감지 범위(면) · 클러스터"],
			[K.AMBER, "레이더 감지 객체 (앞면 사각 판) · 사고 현장"], [Color(1, 0.62, 0.25), "Tele-15"],
			[K.ACCENT, "Pandar40P (세기)"], [Color.WHITE, "GNSS 정답 궤적 / 측정(상태색)"]]:
		var h := HBoxContainer.new()
		h.add_child(K.label(K.ic(K.I_CIRCLE), it[0], 10))
		h.add_child(K.label(it[1], K.TEXT, 12))
		legend_box.add_child(h)
	_ignore_mouse(dash_panel)

func _ignore_mouse(n: Node) -> void:
	if n is Control:
		(n as Control).mouse_filter = Control.MOUSE_FILTER_IGNORE
	for c in n.get_children():
		_ignore_mouse(c)

func _build_camera_panel() -> void:
	cam_panel = PanelContainer.new()
	K.eat_mouse(cam_panel)
	cam_panel.add_theme_stylebox_override("panel", K.panel_style(Color(K.BG1, 0.95), 12, 10))
	ui.add_child(cam_panel)
	var v := VBoxContainer.new()
	v.name = "v"
	cam_panel.add_child(v)
	var h := HBoxContainer.new()
	h.name = "h"
	v.add_child(h)
	h.add_child(K.chip(K.ic(K.I_CAMERA) + "  Arducam B0495", K.ACCENT))
	h.add_child(K.chip("Godot", K.TEAL))
	var lb := K.btn("라벨", "정답 라벨 영상 보기 (도로·차선·차량… — /ground_truth/camera/arducam/labels 와 같은 내용)", true)
	lb.add_theme_font_size_override("font_size", 12)
	lb.toggled.connect(func(on):
		show_labels = on
		if panel_mat:
			panel_mat.set_shader_parameter("show_labels", on))
	h.add_child(lb)
	var info := K.label("", K.MUTED, 12)
	info.name = "info"
	info.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	h.add_child(info)
	var x := K.btn(K.ic(K.I_XMARK))
	x.pressed.connect(func(): _on_edit("view.camera", false))
	h.add_child(x)
	var tr := TextureRect.new()
	tr.name = "img"
	tr.custom_minimum_size = Vector2(500, 313)
	tr.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
	tr.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_COVERED
	v.add_child(tr)

func _build_help() -> void:
	help_layer = Control.new()
	help_layer.set_anchors_preset(Control.PRESET_FULL_RECT)
	help_layer.visible = false
	ui.add_child(help_layer)
	var dim := ColorRect.new()
	dim.color = Color(0, 0, 0, 0.45)
	dim.set_anchors_preset(Control.PRESET_FULL_RECT)
	dim.gui_input.connect(func(e): if e is InputEventMouseButton and e.pressed: help_layer.visible = false)
	help_layer.add_child(dim)
	var cc := CenterContainer.new()
	cc.set_anchors_preset(Control.PRESET_FULL_RECT)
	cc.mouse_filter = Control.MOUSE_FILTER_IGNORE
	help_layer.add_child(cc)
	var pc := PanelContainer.new()
	pc.add_theme_stylebox_override("panel", K.panel_style(K.BG1, 14, 20, K.BORDER))
	pc.custom_minimum_size = Vector2(560, 0)
	K.eat_mouse(pc)
	cc.add_child(pc)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 10)
	pc.add_child(v)
	var t := K.label(K.ic(K.I_QUESTION) + "  조작 도움말", K.TEXT, 20)
	t.set_meta("bold", true)
	v.add_child(t)
	var gr := GridContainer.new()
	gr.columns = 2
	gr.add_theme_constant_override("h_separation", 16)
	gr.add_theme_constant_override("v_separation", 6)
	v.add_child(gr)
	for it in [["↑ / ↓", "비콘 전진 / 후진 (ROS /cmd_vel이 오면 그쪽 우선)"], ["← / →", "비콘 회전"],
			["좌클릭 드래그", "시점 회전"], ["우클릭 드래그", "시점 이동 (따라가기 해제)"], ["휠", "확대 / 축소"],
			["F", "비콘 따라가기"], ["1  2  3", "비콘 / 전체 / 터널 시점"], ["Space", "일시정지 / 재생"],
			["R", "시나리오 재시작"], ["G", "맵 재생성"], ["U", "센서타워 펴기 / 접기"], ["L", "경광등 켜기 / 끄기"], ["K", "서치라이트 켜기 / 끄기"], ["N", "수동 스폰 (개발 모드, 교통 탭 설정)"],
			["Ctrl+K", "명령 팔레트 (모든 명령·설정 찾기)"], ["Ctrl+F", "설정 검색"], ["Ctrl+B", "사이드바 접기 / 펴기"],
			["우클릭 (설정 항목)", "기본값으로 · 즐겨찾기"], ["F1", "도움말"]]:
		var c := K.chip(it[0], K.ACCENT)
		c.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
		c.custom_minimum_size = Vector2(130, 0)
		gr.add_child(c)
		gr.add_child(K.label(it[1]))
	v.add_child(K.label("주황 기둥 = 사고 현장,  비콘 위 짧은 선 = GNSS 위치 (색 = RTK 상태)", K.MUTED, 13))
	var b := K.primary(K.btn("닫기"))
	b.pressed.connect(func(): help_layer.visible = false)
	v.add_child(b)

func _update_ui() -> void:
	sidebar.set_time(float(st["t"]))
	var paused: bool = st.get("paused", false)
	btn_pause.text = K.ic(K.I_PLAY if paused else K.I_PAUSE)
	for b in speed_btns:
		b.set_pressed_no_signal(absf(float(b.get_meta("rtf")) - float(st.get("rtf", 1.0))) < 1e-3)
	lbl_time.text = "%s  %.1f s · RTF %.2f" % [K.ic(K.I_CLOCK), float(st["t"]), float(st["rtf_meas"])]
	live_chip.text = (K.ic(K.I_CIRCLE) + "  실행") if not paused else (K.ic(K.I_PAUSE) + "  정지")
	K.set_chip_color(live_chip, K.OK if not paused else K.MUTED)
	FX.pulse(live_chip, not paused, 0.55, 1.6)
	lbl_env.text = K.ic(_env_icon()) + "  " + str(world_msg.get("env_label", ""))
	var src: String = st["cmd_src"]
	lbl_cmd.text = K.ic(K.I_GAMEPAD) + ("  " + src if src != "-" else "")
	K.set_chip_color(lbl_cmd, K.OK if src != "-" else K.MUTED)
	var ros: bool = st.get("ros", false)
	lbl_ros.text = K.ic(K.I_LINK) + (("  ROS2 · %s" % str(hello.get("ros_domain"))) if ros else "")
	lbl_ros.tooltip_text = ("ROS2 연동 · 도메인 %s" % str(hello.get("ros_domain"))) if ros else "ROS2 없음 (단독 실행)"
	K.set_chip_color(lbl_ros, K.ACCENT if ros else K.MUTED)
	FX.roll(dash["v"], float(st["v"]), "%+.1f m/s", 0.15)
	FX.roll(dash["acc"], float(st["acc_dist"]), "%.0f m", 0.15)
	var g = st.get("gnss")
	dash["gnss"].visible = typeof(g) == TYPE_DICTIONARY
	if typeof(g) == TYPE_DICTIONARY:
		dash["gnss"].text = "%s  GNSS %s · σ %.2f m" % [K.ic(K.I_SAT), g["name"], float(g["hacc"])]
		var gc := {4: K.OK, 5: K.WARN, 1: K.AMBER, 0: K.DANGER}
		K.set_chip_color(dash["gnss"], gc.get(int(g["status"]), K.MUTED))
		FX.pulse(dash["gnss"], int(g["status"]) in [0, 1])            # 단독 측위·신호 없음: 깜빡여 경고
	if st.get("damaged", false):
		dash["damage"].text = K.ic(K.I_BURST) + "  비콘 파손 — 명령 무시"
		K.set_chip_color(dash["damage"], K.DANGER)
		dash["damage"].visible = true
		FX.pulse(dash["damage"], true)
	elif st.get("contact") != null:
		dash["damage"].text = K.ic(K.I_HAND) + "  접촉: " + str(st["contact"])
		K.set_chip_color(dash["damage"], K.WARN)
		dash["damage"].visible = true
	else:
		dash["damage"].visible = false
		FX.pulse(dash["damage"], false)
	var oe = st.get("odom_err")
	if typeof(oe) == TYPE_ARRAY:
		dash["odom"].text = "휠 오도메트리 오차 %.2f m · %.1f°" % [float(oe[0]), rad_to_deg(float(oe[1]))]
	# 비콘 조명 버튼 (눌림 = 켜짐, 실제 상태를 따름)
	var lo = st.get("light_on")
	if typeof(lo) == TYPE_DICTIONARY:
		btn_warn.set_pressed_no_signal(bool(lo["warning"]))
		btn_search.set_pressed_no_signal(bool(lo["search"]))
		FX.pulse(btn_warn, bool(lo["warning"]), 0.7, 0.8)
	# 접이식 센서타워
	var ms = st.get("mast")
	var has_mast := typeof(ms) == TYPE_DICTIONARY
	btn_mast.visible = has_mast
	dash["mast_row"].visible = has_mast
	if has_mast:
		var frac := float(ms["frac"])
		var deploying := int(ms["target"]) == 1
		var txt: String
		var col: Color
		if frac >= 0.999:
			txt = "센서타워 펴짐 — 작업 자세"
			col = K.OK
		elif frac <= 0.001 and not deploying:
			txt = "센서타워 접힘"
			col = K.MUTED
		else:
			txt = "센서타워 %s %d%%" % ["펴는 중" if deploying else "접는 중", int(round(frac * 100))]
			col = K.WARN
		dash["mast"].text = K.ic(K.I_UP if deploying else K.I_DOWN) + "  " + txt
		K.set_chip_color(dash["mast"], col)
		dash["mast_ring"].col = col
		dash["mast_ring"].set_value(frac)
		btn_mast.text = K.ic(K.I_DOWN if deploying else K.I_UP) + ("  접기" if deploying else "  펴기")
	var c: Dictionary = st["counts"]
	FX.roll(dash["active"], float(st["n_active"]), "%d", 0.25)
	for k in ["noticed", "lane_change", "brake", "scc_lock"]:
		FX.roll(dash[k], float(c.get(k, 0)), "%d")
	FX.roll(dash["scc_follow"], float(st["scc_follow"]), "%d", 0.25)
	var crash := int(c.get("crash", 0))
	if crash > int(last_counts.get("crash", 0)):
		FX.pop(dash["crash"], 1.25)
	last_counts = c
	dash["crash"].text = "%s  추돌 %d  ·  비콘 추돌 %d" % [K.ic(K.I_BURST if crash else K.I_CHECK), crash,
		int(c.get("beacon_hit", 0))]
	K.set_chip_color(dash["crash"], K.DANGER if crash else K.OK)

func _env_icon() -> int:
	var e = world_msg.get("env", {})
	if typeof(e) != TYPE_DICTIONARY:
		return K.I_SUN
	var wx: String = e.get("weather", "")
	if wx == "rain":
		return K.I_RAIN
	if wx == "snow":
		return K.I_SNOW
	if wx == "fog":
		return K.I_SMOG
	var tod: String = e.get("time_of_day", "")
	return {"night": K.I_MOON, "dusk": K.I_CLOUD_SUN}.get(tod, K.I_SUN)
