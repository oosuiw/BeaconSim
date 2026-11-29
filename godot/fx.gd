extends RefCounted
## 움직임(애니메이션) 공용 모듈: 기준값(지속시간·가속), 효과 함수, 움직이는 위젯.
## 원칙: 상태 변화를 알려 주는 곳에만 쓴다. "움직임 줄이기"(view.reduce_motion)면 즉시 전환.

const K = preload("res://ui_kit.gd")

const DUR_S := 0.12          # 눌림·작은 상태 변화
const DUR_M := 0.20          # 기본 전환 (탭·세그먼트·스위치)
const DUR_L := 0.32          # 큰 전환 (패널·토스트·대화상자)

static func d(t: float) -> float:
	return K.dur(t)

## 기본 트윈: 끝으로 갈수록 부드럽게 멈춤 (cubic out)
static func tw(n: Node, par := false) -> Tween:
	var t := n.create_tween().set_trans(Tween.TRANS_CUBIC).set_ease(Tween.EASE_OUT)
	if par:
		t.set_parallel(true)
	return t

static func _center_pivot(c: Control) -> void:
	c.pivot_offset = c.size / 2.0

## 나타남: 투명 → 불투명 (+ 아래에서 살짝 올라옴, 컨테이너 밖 컨트롤만 위치 이동)
static func fade_in(c: CanvasItem, dur := DUR_M, rise := 0.0) -> void:
	c.visible = true
	c.modulate.a = 0.0
	var t := tw(c, true)
	t.tween_property(c, "modulate:a", 1.0, d(dur))
	if rise != 0.0 and c is Control:
		var p: Vector2 = (c as Control).position
		(c as Control).position = p + Vector2(0, rise)
		t.tween_property(c, "position", p, d(dur))

## 사라짐: 끝나면 숨김 (free=true 면 지움)
static func fade_out(c: CanvasItem, dur := DUR_M, free := false) -> void:
	var t := tw(c)
	t.tween_property(c, "modulate:a", 0.0, d(dur))
	t.tween_callback(func():
		if free:
			c.queue_free()
		else:
			c.visible = false
			c.modulate.a = 1.0)

## 버튼 눌림: 누르면 살짝 작아지고 떼면 돌아옴, 마우스 올리면 아주 살짝 커짐
static func press_fx(b: BaseButton) -> void:
	b.resized.connect(func(): _center_pivot(b))
	b.button_down.connect(func(): tw(b).tween_property(b, "scale", Vector2(0.96, 0.96), d(DUR_S)))
	b.button_up.connect(func(): tw(b).tween_property(b, "scale", Vector2.ONE, d(DUR_M)))
	b.mouse_exited.connect(func(): if not b.is_pressed() or not b.toggle_mode: tw(b).tween_property(b, "scale", Vector2.ONE, d(DUR_S)))

## 튀기: 커졌다 돌아옴 (값이 바뀐 숫자, 새로 생긴 배지)
static func pop(c: Control, amount := 1.12) -> void:
	_center_pivot(c)
	var t := c.create_tween().set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)
	c.scale = Vector2(amount, amount)
	t.tween_property(c, "scale", Vector2.ONE, d(DUR_L))

## 흔들기: 잘못된 입력·실패한 동작
static func shake(c: Control, px := 8.0) -> void:
	if K.reduce_motion:
		return
	var p := c.position
	var t := c.create_tween()
	for i in range(6):
		t.tween_property(c, "position", p + Vector2(px * (1 if i % 2 == 0 else -1) * (1.0 - i / 6.0), 0), 0.04)
	t.tween_property(c, "position", p, 0.04)

## 펄스: 켜져 있는 동안 밝기가 숨 쉬듯 (on=false 면 멈춤)
static func pulse(c: CanvasItem, on: bool, lo := 0.45, period := 1.2) -> void:
	var old = (c.get_meta("pulse_tw") if c.has_meta("pulse_tw") else null)
	if on and old != null and is_instance_valid(old) and (old as Tween).is_running():
		return
	if old != null and is_instance_valid(old):
		(old as Tween).kill()
	c.set_meta("pulse_tw", null)
	c.modulate.a = 1.0
	if not on or K.reduce_motion:
		return
	var t := c.create_tween().set_loops().set_trans(Tween.TRANS_SINE).set_ease(Tween.EASE_IN_OUT)
	t.tween_property(c, "modulate:a", lo, period / 2.0)
	t.tween_property(c, "modulate:a", 1.0, period / 2.0)
	c.set_meta("pulse_tw", t)

## 숫자 롤링: 라벨의 숫자를 이전 값에서 새 값으로 굴림 (fmt: "%d", "%.1f m/s" ...)
static func roll(l: Label, to: float, fmt: String, dur := DUR_L) -> void:
	var from: float = l.get_meta("num", to)
	l.set_meta("num", to)
	if absf(from - to) < 1e-9 or K.reduce_motion:
		l.text = fmt % (int(round(to)) if fmt.contains("%d") else to)
		return
	var old = (l.get_meta("roll_tw") if l.has_meta("roll_tw") else null)
	if old != null and is_instance_valid(old):
		(old as Tween).kill()
	var t := l.create_tween().set_trans(Tween.TRANS_CUBIC).set_ease(Tween.EASE_OUT)
	t.tween_method(func(x: float): l.text = fmt % (int(round(x)) if fmt.contains("%d") else x), from, to, dur)
	l.set_meta("roll_tw", t)
	if fmt.contains("%d") and int(round(from)) != int(round(to)):
		pop(l, 1.08)

## 깜빡여 강조 (검색으로 찾은 항목): 배경이 두 번 밝아졌다 사라짐
static func flash(c: Control) -> void:
	var r := ColorRect.new()
	r.color = Color(K.ACCENT, 0.0)
	r.mouse_filter = Control.MOUSE_FILTER_IGNORE
	r.set_anchors_preset(Control.PRESET_FULL_RECT)
	r.offset_left = -4
	r.offset_right = 4
	r.offset_top = -2
	r.offset_bottom = 2
	c.add_child(r)
	var t := r.create_tween()
	for i in range(2):
		t.tween_property(r, "color:a", 0.28, 0.18)
		t.tween_property(r, "color:a", 0.0, 0.32)
	t.tween_callback(r.queue_free)


# ================================================================== 움직이는 위젯

## 스피너: 돌아가는 호
class Spinner extends Control:
	var col := K.ACCENT
	var ang := 0.0
	func _init(sz := 22.0, c := K.ACCENT) -> void:
		custom_minimum_size = Vector2(sz, sz)
		col = c
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func _process(dt: float) -> void:
		if is_visible_in_tree():
			ang = fmod(ang + dt * TAU * (0.2 if K.reduce_motion else 1.1), TAU)
			queue_redraw()
	func _draw() -> void:
		var r := minf(size.x, size.y) / 2.0 - 2.0
		draw_arc(size / 2.0, r, 0, TAU, 40, Color(col, 0.18), 2.5, true)
		draw_arc(size / 2.0, r, ang, ang + TAU * 0.3, 24, col, 2.5, true)

## 점 로딩: 점 세 개가 차례로 튐
class Dots extends Control:
	var col := K.ACCENT
	var t := 0.0
	func _init(c := K.ACCENT) -> void:
		custom_minimum_size = Vector2(40, 14)
		col = c
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func _process(dt: float) -> void:
		if is_visible_in_tree():
			t += dt
			queue_redraw()
	func _draw() -> void:
		for i in range(3):
			var ph := fmod(t * 2.2 - i * 0.22, 1.0)
			var k := 0.0 if K.reduce_motion else maxf(0.0, sin(ph * PI))
			draw_circle(Vector2(8 + i * 12, size.y / 2.0 - k * 3.0), 3.2, Color(col, 0.35 + 0.65 * k))

## 스켈레톤(시머): 내용이 오기 전 회색 줄 + 빛이 지나감
class Skeleton extends Control:
	var lines := 3
	var t := 0.0
	func _init(n := 3) -> void:
		lines = n
		custom_minimum_size = Vector2(0, n * 18)
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func _process(dt: float) -> void:
		if is_visible_in_tree():
			t = fmod(t + dt * 0.8, 1.6)
			queue_redraw()
	func _draw() -> void:
		for i in range(lines):
			var w := size.x * (0.9 if i == 0 else (0.75 if i % 2 else 0.6))
			var rc := Rect2(0, i * 18 + 3, w, 11)
			draw_rect(rc, Color(K.BG3, 0.9))
			if not K.reduce_motion:
				var x := (t - 0.3) * size.x
				var sh := Rect2(maxf(rc.position.x, x), rc.position.y, minf(60, maxf(0, rc.end.x - x)), rc.size.y)
				if sh.size.x > 0:
					draw_rect(sh, Color(1, 1, 1, 0.07))

## 스위치: 켜고 끌 때 손잡이가 미끄러지고 바탕색이 바뀜 (CheckBox 와 같은 신호: toggled)
class Switch extends Button:
	var knob := 0.0
	var label_text := ""
	var marked := false          # 지금 적용된 값과 다름 (이름 앞 점)
	func _init(txt := "") -> void:
		toggle_mode = true
		flat = true
		focus_mode = Control.FOCUS_NONE
		label_text = txt
		text = ""
		custom_minimum_size = Vector2(0, 28)
		mouse_default_cursor_shape = Control.CURSOR_POINTING_HAND
		for st in ["normal", "hover", "pressed", "hover_pressed", "disabled", "focus"]:
			add_theme_stylebox_override(st, StyleBoxEmpty.new())
	func _process(_dt: float) -> void:
		var target := 1.0 if button_pressed else 0.0
		if absf(knob - target) > 0.001:
			knob = move_toward(knob, target, _dt / maxf(K.dur(0.2), 0.001))
			queue_redraw()
	func _draw() -> void:
		var a := 0.45 if disabled else 1.0
		var tw_ := 38.0
		var th := 20.0
		var y := (size.y - th) / 2.0
		var on_col := Color(K.ACCENT, a)
		var off_col := Color(K.BG3, a)
		var bg := off_col.lerp(on_col, knob)
		draw_rect(Rect2(th / 2.0, y, tw_ - th, th), bg)
		draw_circle(Vector2(th / 2.0, y + th / 2.0), th / 2.0, bg)
		draw_circle(Vector2(tw_ - th / 2.0, y + th / 2.0), th / 2.0, bg)
		var kx: float = lerpf(th / 2.0, tw_ - th / 2.0, knob)
		draw_circle(Vector2(kx, y + th / 2.0), th / 2.0 - 3.0, Color(K.TEXT if not disabled else K.MUTED, a))
		var f := get_theme_font("font")
		var fs := get_theme_font_size("font_size")
		var lx := tw_ + 10
		if marked:
			draw_circle(Vector2(lx + 4, size.y / 2.0), 3.5, K.ACCENT)
			lx += 14
		draw_string(f, Vector2(lx, size.y / 2.0 + fs * 0.35), label_text, HORIZONTAL_ALIGNMENT_LEFT, -1, fs,
			Color(K.ACCENT if marked else K.TEXT, a))
	func _get_minimum_size() -> Vector2:
		var f := get_theme_font("font")
		var fs := get_theme_font_size("font_size")
		return Vector2(48 + f.get_string_size(label_text, HORIZONTAL_ALIGNMENT_LEFT, -1, fs).x, 28)

## 원형 진행: 0~1 (가운데 글자 선택)
class Ring extends Control:
	var value := 0.0
	var shown := 0.0
	var col := K.ACCENT
	var text := ""
	func _init(sz := 44.0, c := K.ACCENT) -> void:
		custom_minimum_size = Vector2(sz, sz)
		col = c
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func _process(dt: float) -> void:
		if absf(shown - value) > 0.001:
			shown = lerpf(shown, value, 1.0 if K.reduce_motion else minf(1.0, dt * 8.0))
			queue_redraw()
	func set_value(v: float, txt := "") -> void:
		value = clampf(v, 0.0, 1.0)
		if txt != text:
			text = txt
			queue_redraw()
	func _draw() -> void:
		var r := minf(size.x, size.y) / 2.0 - 3.0
		var c := size / 2.0
		draw_arc(c, r, 0, TAU, 48, Color(K.BG3, 1.0), 4.0, true)
		if shown > 0.002:
			draw_arc(c, r, -PI / 2.0, -PI / 2.0 + TAU * shown, 48, col, 4.0, true)
		if text != "":
			var f := get_theme_font("font")
			var fs := 11
			var w := f.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, fs).x
			draw_string(f, Vector2(c.x - w / 2.0, c.y + fs * 0.35), text, HORIZONTAL_ALIGNMENT_LEFT, -1, fs, K.TEXT)

## 단계 표시: 점과 선, 지금 단계는 커지고 지난 단계는 체크
class Steps extends Control:
	var labels: Array = []
	var cur := 0
	var shown := 0.0
	func _init(names: Array) -> void:
		labels = names
		custom_minimum_size = Vector2(80 * names.size(), 46)
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func set_step(i: int) -> void:
		cur = clampi(i, 0, labels.size())
	func _process(dt: float) -> void:
		if absf(shown - cur) > 0.001:
			shown = move_toward(shown, cur, dt * (40.0 if K.reduce_motion else 3.0))
			queue_redraw()
	func _draw() -> void:
		var n := labels.size()
		var gap := size.x / n
		var y := 12.0
		draw_line(Vector2(gap / 2, y), Vector2(size.x - gap / 2, y), K.BG3, 2.0)
		draw_line(Vector2(gap / 2, y), Vector2(gap / 2 + gap * minf(shown, n - 1), y), K.ACCENT, 2.0)
		var f := get_theme_font("font")
		for i in range(n):
			var x := gap / 2 + gap * i
			var done := shown >= i + 0.999
			var active := absf(shown - i) < 0.999 and not done
			var col := K.OK if done else (K.ACCENT if active else K.BG3)
			draw_circle(Vector2(x, y), 9.0 if active else 7.0, col)
			if done:
				draw_polyline(PackedVector2Array([Vector2(x - 3.5, y), Vector2(x - 1, y + 3), Vector2(x + 4, y - 3)]), K.BG0, 2.0, true)
			var fs := 12
			var s: String = labels[i]
			var w := f.get_string_size(s, HORIZONTAL_ALIGNMENT_LEFT, -1, fs).x
			draw_string(f, Vector2(x - w / 2, y + 28), s, HORIZONTAL_ALIGNMENT_LEFT, -1, fs, K.TEXT if (active or done) else K.MUTED)

## 배지: 숫자가 있는 빨간 동그라미 (0 이면 숨김, 늘면 튐)
class Badge extends Label:
	var n := 0
	func _init(c := K.DANGER) -> void:
		horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
		vertical_alignment = VERTICAL_ALIGNMENT_CENTER
		add_theme_font_size_override("font_size", 11)
		add_theme_color_override("font_color", Color.WHITE)
		var s := K.panel_style(c, 999, 5)
		s.content_margin_top = 0
		s.content_margin_bottom = 0
		add_theme_stylebox_override("normal", s)
		custom_minimum_size = Vector2(18, 18)
		mouse_filter = Control.MOUSE_FILTER_IGNORE
		visible = false
	func set_count(k: int, dot := false) -> void:
		var grew := k > n
		n = k
		visible = k > 0
		text = "" if dot else (str(k) if k < 100 else "99+")
		custom_minimum_size = Vector2(8, 8) if dot else Vector2(18, 18)
		if grew and visible and not K.reduce_motion:
			pivot_offset = size / 2.0
			scale = Vector2(1.35, 1.35)
			create_tween().set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT).tween_property(self, "scale", Vector2.ONE, 0.32)

## 체크 그리기: 원이 차오르고 체크가 그려짐 (합격 표시)
class CheckDraw extends Control:
	var t := 0.0
	var col := K.OK
	func _init(sz := 56.0, c := K.OK) -> void:
		custom_minimum_size = Vector2(sz, sz)
		col = c
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func play() -> void:
		t = 1.0 if K.reduce_motion else 0.0
		var tw_ := create_tween()
		tw_.tween_property(self, "t", 1.0, K.dur(0.7)).set_trans(Tween.TRANS_CUBIC).set_ease(Tween.EASE_OUT)
	func _process(_dt: float) -> void:
		queue_redraw()
	func _draw() -> void:
		var c := size / 2.0
		var r := minf(size.x, size.y) / 2.0 - 3.0
		var a := clampf(t / 0.5, 0.0, 1.0)
		draw_arc(c, r, -PI / 2, -PI / 2 + TAU * a, 48, col, 3.5, true)
		var b := clampf((t - 0.45) / 0.55, 0.0, 1.0)
		if b > 0:
			var p0 := c + Vector2(-r * 0.42, 0)
			var p1 := c + Vector2(-r * 0.1, r * 0.32)
			var p2 := c + Vector2(r * 0.45, -r * 0.3)
			var pts := PackedVector2Array([p0])
			if b < 0.4:
				pts.append(p0.lerp(p1, b / 0.4))
			else:
				pts.append(p1)
				pts.append(p1.lerp(p2, (b - 0.4) / 0.6))
			draw_polyline(pts, col, 4.0, true)

## 컨페티: 한 번 터지고 사라짐
class Confetti extends Control:
	var parts: Array = []
	var age := 0.0
	func _init() -> void:
		mouse_filter = Control.MOUSE_FILTER_IGNORE
		set_anchors_preset(Control.PRESET_FULL_RECT)
	func burst(at: Vector2, n := 90) -> void:
		if K.reduce_motion:
			queue_free()
			return
		var cols := [K.ACCENT, K.OK, K.WARN, K.SCC, K.TEAL, K.DANGER]
		for i in range(n):
			var a := randf_range(-PI, 0)
			var sp := randf_range(220, 620)
			parts.append({"p": at, "v": Vector2(cos(a), sin(a)) * sp + Vector2(randf_range(-60, 60), 0),
				"c": cols[i % cols.size()], "r": randf_range(0, TAU), "w": randf_range(-8, 8), "s": randf_range(4, 8)})
	func _process(dt: float) -> void:
		age += dt
		for p in parts:
			p["v"] += Vector2(0, 900) * dt
			p["v"] *= 0.99
			p["p"] += p["v"] * dt
			p["r"] += p["w"] * dt
		queue_redraw()
		if age > 2.6:
			queue_free()
	func _draw() -> void:
		var fade := clampf(2.6 - age, 0.0, 1.0)
		for p in parts:
			draw_set_transform(p["p"], p["r"], Vector2.ONE)
			draw_rect(Rect2(-p["s"] / 2, -p["s"] / 4, p["s"], p["s"] / 2), Color(p["c"], fade))
		draw_set_transform(Vector2.ZERO, 0, Vector2.ONE)

## 페이지 인디케이터: 점 n 개, 지금 페이지는 길쭉한 막대로 (미끄러짐)
class PageDots extends Control:
	var n := 3
	var cur := 0
	var shown := 0.0
	const GAP := 22.0
	func _init(count := 3) -> void:
		n = count
		custom_minimum_size = Vector2(GAP * count + 16, 14)
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func set_page(i: int) -> void:
		cur = i
	func _process(dt: float) -> void:
		if absf(shown - cur) > 0.001:
			shown = move_toward(shown, cur, dt * (40.0 if K.reduce_motion else 6.0))
			queue_redraw()
	func _draw() -> void:
		var x0 := (size.x - GAP * n) / 2.0 + GAP / 2.0
		var y := size.y / 2.0
		for i in range(n):                            # 지금 페이지 자리는 막대가 덮으므로 점을 그리지 않음
			if absf(i - shown) > 0.5:
				draw_circle(Vector2(x0 + GAP * i, y), 3.5, Color(K.MUTED, 0.55))
		var x := x0 + GAP * shown
		var hw := 6.0                                 # 막대 = 가운데 길이 12 + 양 끝 반원 (점 간격 22 안)
		draw_rect(Rect2(x - hw, y - 3.5, hw * 2, 7), K.ACCENT)
		draw_circle(Vector2(x - hw, y), 3.5, K.ACCENT)
		draw_circle(Vector2(x + hw, y), 3.5, K.ACCENT)

## 미끄러지는 선택 표시: 형제 버튼들 뒤에서 선택된 버튼 자리로 움직이는 둥근 판 (세그먼트·탭)
class Slider_ extends Panel:
	var target: Control = null
	func _init(col := Color(K.ACCENT, 0.85), radius := 8) -> void:
		mouse_filter = Control.MOUSE_FILTER_IGNORE
		add_theme_stylebox_override("panel", K.panel_style(col, radius, 0))
		show_behind_parent = false
	func move_to(c: Control, instant := false) -> void:
		target = c
		if c == null:
			visible = false
			return
		visible = true
		var r := Rect2(c.position, c.size)
		var par := c.get_parent() as Control
		if par != null and par != get_parent():
			r.position += par.position
		if instant or K.reduce_motion or size.x < 1.0:
			position = r.position
			size = r.size
			return
		var t := create_tween().set_trans(Tween.TRANS_CUBIC).set_ease(Tween.EASE_OUT).set_parallel(true)
		t.tween_property(self, "position", r.position, 0.2)
		t.tween_property(self, "size", r.size, 0.2)

