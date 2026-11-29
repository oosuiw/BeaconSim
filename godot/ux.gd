extends Control
## 화면 위에 뜨는 것들: 토스트 · 되돌리기 스낵바 · 생성 단계 표시 · 명령 팔레트(Ctrl+K) · 처음 사용 안내.
## client.gd 가 만들어 ui 맨 위에 붙인다. 버튼은 action(name, arg) 으로 내보낸다 (client._on_action 과 같음).

signal action(name: String, arg: Variant)
signal run(cmd: Callable)

const K = preload("res://ui_kit.gd")
const FX = preload("res://fx.gd")

var left := 380.0                  # 사이드바 폭 (가운데 정렬 기준)
var toast_box: VBoxContainer
var snack: PanelContainer
var snack_lbl: Label
var snack_bar: ProgressBar
var snack_tw: Tween
var build: PanelContainer
var build_steps
var build_lbl: Label
var build_t0 := 0.0
var build_on := false
var pal: Control
var pal_edit: LineEdit
var pal_list: VBoxContainer
var pal_items: Array = []          # [{label, hint, cmd}]
var pal_sel := 0
var pal_src: Callable              # () -> Array  명령 목록 (client 가 줌)
var onb: Control
var onb_page := 0
var onb_dots
var onb_body: VBoxContainer
var font_bold: Font
var curtain: ColorRect

const KIND_COL := {"info": K.ACCENT, "ok": K.OK, "warn": K.WARN, "error": K.DANGER, "scc": K.SCC, "celebrate": K.OK}
const KIND_ICON := {"info": K.I_INFO, "ok": K.I_CHECK, "warn": K.I_WARN, "error": K.I_XCIRCLE, "scc": K.I_GAUGE,
	"celebrate": K.I_FLAG}

func _init() -> void:
	set_anchors_preset(Control.PRESET_FULL_RECT)
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	# 토스트: 위쪽 가운데, 아래로 쌓임
	toast_box = VBoxContainer.new()
	toast_box.add_theme_constant_override("separation", 6)
	toast_box.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(toast_box)
	# 스낵바: 아래쪽 가운데, 되돌리기 버튼 + 남은 시간 막대
	snack = PanelContainer.new()
	snack.add_theme_stylebox_override("panel", K.panel_style(Color(0.13, 0.15, 0.19, 0.98), 10, 12, K.BORDER))
	snack.visible = false
	K.eat_mouse(snack)
	add_child(snack)
	var sv := VBoxContainer.new()
	sv.add_theme_constant_override("separation", 6)
	snack.add_child(sv)
	var sh := HBoxContainer.new()
	sh.add_theme_constant_override("separation", 14)
	sv.add_child(sh)
	snack_lbl = K.label("", K.TEXT, 14)
	sh.add_child(snack_lbl)
	var ub := K.btn(K.ic(K.I_UNDO) + "  되돌리기")
	ub.add_theme_color_override("font_color", K.ACCENT)
	ub.pressed.connect(func():
		action.emit("undo", null)
		_hide_snack())
	sh.add_child(ub)
	var xb := K.btn(K.ic(K.I_XMARK))
	xb.flat = true
	xb.pressed.connect(_hide_snack)
	sh.add_child(xb)
	snack_bar = ProgressBar.new()
	snack_bar.show_percentage = false
	snack_bar.custom_minimum_size = Vector2(0, 3)
	var bg := StyleBoxFlat.new()
	bg.bg_color = Color(K.BG3, 0.6)
	var fg := StyleBoxFlat.new()
	fg.bg_color = K.ACCENT
	snack_bar.add_theme_stylebox_override("background", bg)
	snack_bar.add_theme_stylebox_override("fill", fg)
	sv.add_child(snack_bar)
	curtain = ColorRect.new()                          # 새 장면을 불러오는 동안 3D 영역을 덮는 막 (걷히며 드러남)
	curtain.color = Color(0.035, 0.043, 0.058, 1.0)
	curtain.mouse_filter = Control.MOUSE_FILTER_IGNORE
	curtain.visible = false
	add_child(curtain)
	move_child(curtain, 0)                             # 막은 토스트·진행 표시보다 아래
	_build_progress()
	_build_palette()
	_build_onboarding()

# ------------------------------------------------------------------ 토스트 · 스낵바
func toast(text: String, kind := "info", undo := false) -> void:
	if undo:
		_show_snack(text)
		return
	var col: Color = KIND_COL.get(kind, K.ACCENT)
	var pc := PanelContainer.new()
	var st := K.panel_style(Color(0.10, 0.12, 0.155, 0.97), 999, 14, Color(col, 0.55))
	pc.add_theme_stylebox_override("panel", st)
	pc.mouse_filter = Control.MOUSE_FILTER_IGNORE
	var h := HBoxContainer.new()
	h.add_theme_constant_override("separation", 8)
	pc.add_child(h)
	h.add_child(K.label(K.ic(KIND_ICON.get(kind, K.I_INFO)), col, 15))
	var l := K.label(text if text.length() <= 90 else text.substr(0, 88) + "…", K.TEXT, 14)
	h.add_child(l)
	toast_box.add_child(pc)
	while toast_box.get_child_count() > 4:                 # 너무 많으면 오래된 것부터
		var old := toast_box.get_child(0)
		toast_box.remove_child(old)
		old.queue_free()
	pc.modulate.a = 0.0
	pc.scale = Vector2(0.92, 0.92)
	await get_tree().process_frame
	pc.pivot_offset = pc.size / 2.0
	var t := FX.tw(pc, true)
	t.tween_property(pc, "modulate:a", 1.0, FX.d(FX.DUR_M))
	t.tween_property(pc, "scale", Vector2.ONE, FX.d(FX.DUR_L)).set_trans(Tween.TRANS_BACK)
	if kind == "error":
		FX.shake(pc, 10.0)
	var stay := 4.5 if kind in ["error", "warn"] else 2.8
	await get_tree().create_timer(stay).timeout
	if is_instance_valid(pc):
		FX.fade_out(pc, FX.DUR_L, true)

func _show_snack(text: String) -> void:
	snack_lbl.text = text
	FX.fade_in(snack, FX.DUR_M, 16.0 if not K.reduce_motion else 0.0)
	if snack_tw != null and snack_tw.is_valid():
		snack_tw.kill()
	snack_bar.value = 100.0
	snack_tw = create_tween()
	snack_tw.tween_property(snack_bar, "value", 0.0, 7.0)
	snack_tw.tween_callback(_hide_snack)

func _hide_snack() -> void:
	if snack.visible:
		FX.fade_out(snack, FX.DUR_M)

# ------------------------------------------------------------------ 생성 단계 표시 (맵·시나리오 만드는 동안)
func _build_progress() -> void:
	build = PanelContainer.new()
	build.add_theme_stylebox_override("panel", K.panel_style(Color(K.BG1, 0.96), 14, 18, K.BORDER))
	build.visible = false
	build.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(build)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 12)
	build.add_child(v)
	var h := HBoxContainer.new()
	h.add_theme_constant_override("separation", 10)
	v.add_child(h)
	h.add_child(FX.Spinner.new(24, K.ACCENT))
	build_lbl = K.label("맵·시나리오 만드는 중", K.TEXT, 16)
	build_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	h.add_child(build_lbl)
	h.add_child(FX.Dots.new(K.MUTED))
	build_steps = FX.Steps.new(["도로", "노면·구조물", "센서·교통", "장면 내보내기", "화면"])
	build_steps.custom_minimum_size = Vector2(460, 46)
	v.add_child(build_steps)

func curtain_cover() -> void:
	curtain.visible = true
	curtain.modulate.a = 1.0

func curtain_reveal() -> void:
	if not curtain.visible:
		return
	await get_tree().process_frame                   # 첫 프레임(그림자·안개 준비)은 막 뒤에서
	await get_tree().process_frame
	FX.fade_out(curtain, FX.DUR_L * 2.0)

func set_build(on: bool, stage := 0, n := 5) -> void:
	if on and not build_on:
		build_t0 = Time.get_ticks_msec() / 1000.0
		build_steps.cur = stage
		build_steps.shown = stage
		FX.fade_in(build, FX.DUR_M)
	elif not on and build_on:
		build_steps.set_step(n)
		var t := create_tween()
		t.tween_interval(FX.d(0.55))                       # 마지막 단계까지 다 찬 것을 보여 주고 사라짐
		t.tween_callback(func(): FX.fade_out(build, FX.DUR_L))
	build_on = on
	if on:
		build_steps.set_step(stage)

func _process(_dt: float) -> void:
	var vs := get_viewport_rect().size
	toast_box.size = Vector2.ZERO
	toast_box.position = Vector2(left + (vs.x - left - toast_box.size.x) / 2.0, 76)
	snack.size = Vector2.ZERO
	snack.position = Vector2(left + (vs.x - left - snack.size.x) / 2.0, vs.y - snack.size.y - 24)
	build.size = Vector2.ZERO
	build.position = Vector2(left + (vs.x - left - build.size.x) / 2.0, vs.y * 0.42)
	curtain.position = Vector2(left, 0)
	curtain.size = Vector2(vs.x - left, vs.y)
	if build_on:
		build_lbl.text = "맵·시나리오 만드는 중  ·  %.0f s" % (Time.get_ticks_msec() / 1000.0 - build_t0)

# ------------------------------------------------------------------ 명령 팔레트 (Ctrl+K)
func _build_palette() -> void:
	pal = Control.new()
	pal.set_anchors_preset(Control.PRESET_FULL_RECT)
	pal.visible = false
	add_child(pal)
	var dim := ColorRect.new()
	dim.color = Color(0, 0, 0, 0.4)
	dim.set_anchors_preset(Control.PRESET_FULL_RECT)
	dim.gui_input.connect(func(e): if e is InputEventMouseButton and e.pressed: close_palette())
	pal.add_child(dim)
	var pc := PanelContainer.new()
	pc.add_theme_stylebox_override("panel", K.panel_style(K.BG1, 14, 14, K.BORDER))
	pc.custom_minimum_size = Vector2(620, 0)
	pc.set_anchors_preset(Control.PRESET_CENTER_TOP)
	pc.offset_left = -310
	pc.offset_right = 310
	pc.offset_top = 110
	K.eat_mouse(pc)
	pal.add_child(pc)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 8)
	pc.add_child(v)
	pal_edit = LineEdit.new()
	pal_edit.placeholder_text = K.ic(K.I_SLIDERS) + "  명령이나 설정 이름 입력  —  ↑↓ 고르고 Enter, Esc 닫기"
	pal_edit.text_changed.connect(func(_t): _fill_palette())
	pal_edit.gui_input.connect(_pal_key)
	v.add_child(pal_edit)
	pal_list = VBoxContainer.new()
	pal_list.add_theme_constant_override("separation", 2)
	v.add_child(pal_list)

func open_palette(src: Callable) -> void:
	pal_src = src
	pal.visible = true
	pal_edit.text = ""
	_fill_palette()
	FX.fade_in(pal, FX.DUR_S)
	pal_edit.grab_focus()

func close_palette() -> void:
	if pal.visible:
		pal_edit.release_focus()
		FX.fade_out(pal, FX.DUR_S)

func _fill_palette() -> void:
	for c in pal_list.get_children():
		c.queue_free()
	var q := pal_edit.text.strip_edges().to_lower()
	pal_items = []
	for it in pal_src.call():
		if q == "" or str(it["label"]).to_lower().contains(q) or str(it.get("hint", "")).to_lower().contains(q):
			pal_items.append(it)
	pal_items = pal_items.slice(0, 12)
	pal_sel = 0
	for i in range(pal_items.size()):
		var it: Dictionary = pal_items[i]
		var b := K.btn("")
		b.alignment = HORIZONTAL_ALIGNMENT_LEFT
		b.custom_minimum_size = Vector2(0, 34)
		var h := HBoxContainer.new()
		h.set_anchors_preset(Control.PRESET_FULL_RECT)
		h.offset_left = 10
		h.offset_right = -10
		h.mouse_filter = Control.MOUSE_FILTER_IGNORE
		b.add_child(h)
		var l := K.label(K.ic(int(it.get("icon", K.I_CHEV_R))) + "   " + str(it["label"]), K.TEXT, 14)
		l.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		l.mouse_filter = Control.MOUSE_FILTER_IGNORE
		h.add_child(l)
		var hint := K.label(str(it.get("hint", "")), K.MUTED, 12)
		hint.mouse_filter = Control.MOUSE_FILTER_IGNORE
		h.add_child(hint)
		var cmd: Callable = it["cmd"]
		b.pressed.connect(func(): _pal_run(cmd))
		b.mouse_entered.connect(func():
			pal_sel = i
			_pal_hilite())
		pal_list.add_child(b)
	if pal_items.is_empty():
		pal_list.add_child(K.label("  맞는 명령이 없습니다", K.MUTED, 13))
		FX.shake(pal_edit, 6.0)
	_pal_hilite()

func _pal_hilite() -> void:
	var bs := pal_list.get_children()
	for i in range(bs.size()):
		if bs[i] is Button:
			bs[i].add_theme_stylebox_override("normal", K.panel_style(Color(K.ACCENT, 0.22) if i == pal_sel else K.BG2, 8, 10))

func _pal_key(e: InputEvent) -> void:
	if not (e is InputEventKey and e.pressed):
		return
	var kc := (e as InputEventKey).physical_keycode
	if kc == KEY_DOWN:
		pal_sel = mini(pal_sel + 1, maxi(pal_items.size() - 1, 0))
		_pal_hilite()
		pal_edit.accept_event()
	elif kc == KEY_UP:
		pal_sel = maxi(pal_sel - 1, 0)
		_pal_hilite()
		pal_edit.accept_event()
	elif kc in [KEY_ENTER, KEY_KP_ENTER]:
		if pal_sel < pal_items.size():
			_pal_run(pal_items[pal_sel]["cmd"])
		pal_edit.accept_event()
	elif kc == KEY_ESCAPE:
		close_palette()
		pal_edit.accept_event()

func _pal_run(cmd: Callable) -> void:
	close_palette()
	cmd.call()

# ------------------------------------------------------------------ 처음 사용 안내 (3 쪽)
const ONB := [
	[K.I_HOUSE, "1. 모드 고르기", "시작 화면에서 개발(자유 조작) · 시험(합격 기준으로 채점) · 회귀(저장한 시나리오 일괄 실행) 중 하나를 고릅니다. 언제든 왼쪽 위 집 아이콘으로 돌아갈 수 있어요."],
	[K.I_SLIDERS, "2. 조건 바꾸기", "왼쪽 탭(맵 · 시나리오 · 교통 · 환경)에서 조건을 바꿉니다. 재시작해야 반영되는 항목은 이름 앞 ● 와 탭 배지로 보이고, 위쪽 '적용 (재시작)' 으로 한 번에 반영합니다. 설정 이름은 Ctrl+F 로 찾고, 항목을 우클릭하면 기본값·즐겨찾기."],
	[K.I_PLAY, "3. 실행하고 보기", "Space 일시정지, R 재시작, G 맵 재생성, N 수동 스폰. Ctrl+K 로 모든 명령을 찾아 실행할 수 있어요. 결과는 오른쪽 대시보드 · 아래 카메라 창 · 위쪽 알림으로 보입니다. 단축키 전체는 F1."],
]

func _build_onboarding() -> void:
	onb = Control.new()
	onb.set_anchors_preset(Control.PRESET_FULL_RECT)
	onb.visible = false
	add_child(onb)
	var dim := ColorRect.new()
	dim.color = Color(0, 0, 0, 0.5)
	dim.set_anchors_preset(Control.PRESET_FULL_RECT)
	onb.add_child(dim)
	var cc := CenterContainer.new()
	cc.set_anchors_preset(Control.PRESET_FULL_RECT)
	cc.mouse_filter = Control.MOUSE_FILTER_IGNORE
	onb.add_child(cc)
	var pc := PanelContainer.new()
	pc.add_theme_stylebox_override("panel", K.panel_style(K.BG1, 16, 24, K.BORDER))
	pc.custom_minimum_size = Vector2(640, 0)
	K.eat_mouse(pc)
	cc.add_child(pc)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 16)
	pc.add_child(v)
	onb_body = VBoxContainer.new()
	onb_body.add_theme_constant_override("separation", 10)
	onb_body.custom_minimum_size = Vector2(0, 120)      # 쪽마다 글 길이가 달라도 상자 크기는 같게
	v.add_child(onb_body)
	onb_dots = FX.PageDots.new(ONB.size())
	onb_dots.size_flags_horizontal = Control.SIZE_SHRINK_CENTER
	v.add_child(onb_dots)
	var h := HBoxContainer.new()
	v.add_child(h)
	var skip := K.btn("건너뛰기")
	skip.pressed.connect(_onb_done)
	h.add_child(skip)
	var sp := Control.new()
	sp.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	h.add_child(sp)
	var prev := K.btn(K.ic(K.I_ARROW_LEFT) + "  이전")
	prev.pressed.connect(func(): _onb_show(maxi(onb_page - 1, 0)))
	h.add_child(prev)
	var nxt := K.primary(K.btn("다음  " + K.ic(K.I_CHEV_R)))
	nxt.name = "next"
	nxt.pressed.connect(func():
		if onb_page >= ONB.size() - 1:
			_onb_done()
		else:
			_onb_show(onb_page + 1))
	h.add_child(nxt)

func show_onboarding() -> void:
	onb.visible = true
	FX.fade_in(onb, FX.DUR_L)
	_onb_show(0)

func _onb_show(i: int) -> void:
	var dir := 1 if i >= onb_page else -1
	onb_page = i
	onb_dots.set_page(i)
	for c in onb_body.get_children():
		c.queue_free()
	var p: Array = ONB[i]
	var t := K.label(K.ic(int(p[0])) + "   " + str(p[1]), K.ACCENT, 22)
	if font_bold:
		t.add_theme_font_override("font", font_bold)
	onb_body.add_child(t)
	var b := K.label(str(p[2]), K.TEXT, 15)
	b.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	onb_body.add_child(b)
	for c in [t, b]:
		c.modulate.a = 0.0
		var tw_ := FX.tw(c)
		tw_.tween_property(c, "modulate:a", 1.0, FX.d(FX.DUR_L))
	var nb := onb.find_child("next", true, false) as Button
	if nb:
		nb.text = ("시작하기  " if i == ONB.size() - 1 else "다음  ") + K.ic(K.I_CHEV_R)
	if dir == 0:
		return

func _onb_done() -> void:
	FX.fade_out(onb, FX.DUR_M)
	action.emit("onboarded", null)
