extends "res://selftest.gd"
## 종료 시험 (BEACONSIM_EXITTEST=<초> 와 --selftest=<폴더>): 사용자처럼 시작 화면에서 개발 카드 → '개발 시작' 버튼을 누르고,
## 주행을 <초> 만큼 돌린 뒤 창 닫기(WM_CLOSE_REQUEST)로 끝낸다. 백엔드 종료 코드가 0 인지 밖에서 확인.

func run(client: Node, dir: String) -> void:
	c = client
	out = dir
	DirAccess.make_dir_recursive_absolute(out)
	while c.mode_msg.is_empty():
		await c.get_tree().process_frame
	var tr := Time.get_ticks_msec()
	while not c.mode_msg.get("robot_ready", false) and Time.get_ticks_msec() - tr < 180000:
		await c.get_tree().process_frame
	await _sleep(0.5)
	await _click(c.start_ui.cards["dev"])
	await _sleep(0.5)
	await _click(c.start_ui.start_btn)
	await _wait_world(-1)
	_check("개발 시작 → 주행 화면", not c.start_ui.visible and c.mode_msg["mode"] == "dev")
	await _sleep(float(OS.get_environment("BEACONSIM_EXITTEST")))
	_check("주행 중 시각 진행", float(c.st.get("t", 0.0)) > 1.0)
	print("EXITTEST 창 닫기")
	c._notification(NOTIFICATION_WM_CLOSE_REQUEST)
