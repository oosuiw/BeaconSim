extends "res://selftest.gd"
## UX 시험 (--selftest=<폴더> 와 BEACONSIM_UXTEST=1): 0.5.0 화면 경험 기능을 눌러 보고 단계마다 화면 저장.
## 명령 팔레트 · 설정 검색 · 빠른 프리셋 → 되돌리기 · 우클릭 메뉴 · 맵 재생성 중 단계 표시/가림막 · 처음 안내 · 사이드바 접기

func run(client: Node, dir: String) -> void:
	c = client
	out = dir
	DirAccess.make_dir_recursive_absolute(out)
	while c.mode_msg.is_empty():
		await c.get_tree().process_frame
	await _sleep(0.5)
	if c.start_ui.visible:
		await _click(c.start_ui.cards["dev"])
		await _sleep(0.4)
		await _click(c.start_ui.start_btn)
	await _wait_world(-1)
	await _sleep(3.0)
	await _shot("u0_dev")
	# 1) 명령 팔레트
	c._open_palette()
	await _sleep(0.5)
	await _shot("u1_palette")
	c.ux.pal_edit.text = "서치"
	c.ux._fill_palette()
	await _sleep(0.4)
	await _shot("u1b_palette_search")
	_check("팔레트: '서치' 로 서치라이트 명령", c.ux.pal_items.size() > 0)
	c.ux.close_palette()
	await _sleep(0.4)
	# 2) 설정 검색 → 이동·강조
	c.sidebar.search.text = "측구"
	c.sidebar._on_search("측구")
	await _sleep(0.5)
	await _shot("u2_search")
	var first = c.sidebar.search_box.get_child(0)
	_check("검색 결과 있음", first is Button)
	if first is Button:
		await _click(first)
		await _sleep(0.15)
		await _shot("u2b_reveal_flash")
		await _sleep(0.6)
	# 3) 빠른 프리셋 → 되돌리기 스낵바 · 변경 배지·점
	await _click(c.quick_box.get_child(1))
	await _sleep(0.8)
	await _shot("u3_quick_snackbar")
	_check("스낵바 표시", c.ux.snack.visible)
	_check("변경 배지 (환경 탭)", c.sidebar.form.tab_badges[3].visible)
	c.sidebar.select_tab(3)
	await _sleep(0.5)
	await _shot("u3b_changed_marks")
	# 되돌리기
	c._on_action("undo")
	await _sleep(1.0)
	_check("되돌리기 → 변경 없음", not c.sidebar.form.tab_badges[3].visible)
	await _shot("u3c_undone")
	# 4) 우클릭 메뉴
	var row: Control = c.sidebar.form.key_row["gnss.sigma_scale"]
	c.sidebar.scroll.ensure_control_visible(row)
	await _sleep(0.3)
	var p := _pt(row, 0.3)
	_move(p, Vector2.ZERO, 0)
	await c.get_tree().process_frame
	_push_mouse(p, true, MOUSE_BUTTON_RIGHT)
	_push_mouse(p, false, MOUSE_BUTTON_RIGHT)
	await _sleep(0.4)
	await _shot("u4_context_menu")
	_check("우클릭 메뉴 표시", c.sidebar.ctx.visible)
	c.sidebar.ctx.hide()
	# 5) 맵 재생성: 단계 표시 · 가림막
	var seq: int = c.world_seq
	await _key(KEY_G)
	await _sleep(1.2)
	await _shot("u5_build_progress")
	_check("생성 단계 표시", c.ux.build.visible)
	await _wait_world(seq)
	await _sleep(0.15)
	await _shot("u5b_curtain_reveal")
	await _sleep(2.0)
	await _shot("u5c_after_build_toast")
	# 6) 처음 안내
	c._on_action("onboarding")
	await _sleep(0.8)
	await _shot("u6_onboarding")
	c.ux._onb_show(1)
	await _sleep(0.6)
	await _shot("u6b_onboarding_p2")
	c.ux._onb_done()
	await _sleep(0.6)
	# 7) 사이드바 접기 · 펴기
	c._set_sidebar(false)
	await _sleep(0.8)
	await _shot("u7_sidebar_closed")
	c._set_sidebar(true)
	await _sleep(0.8)
	# 8) 보기 탭 (움직임 줄이기 · 카메라 크기)
	c.sidebar.select_tab(4)
	await _sleep(0.5)
	await _shot("u8_view_tab")
	print("SELFTEST 끝: 실패 %d" % fails)
	c._send({"type": "quit"})
	c.get_tree().quit()
