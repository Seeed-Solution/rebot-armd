use super::*;
use std::sync::atomic::AtomicUsize;
use tokio::net::TcpListener;
use tokio_tungstenite::accept_hdr_async;
use tokio_tungstenite::tungstenite::handshake::server::{Request, Response};

fn state_json(pump: [u8; 2], valve: [u8; 2], sensor_present: bool, gripped: Option<bool>) -> String {
    serde_json::json!({
        "ev": "state",
        "device_id": "sucker-test",
        "fw": "sucker-3.1",
        "board": "XIAO-ESP32C3",
        "driver_ready": true,
        "pump": pump,
        "valve": valve,
        "test": "-",
        "sensor": {
            "present": sensor_present,
            "vacuum_kpa": serde_json::Value::Null,
            "gripped": gripped,
        },
        "config": {
            "pick_ms": 0,
            "drop_ms": 800,
            "watchdog_ms": 15000,
            "mode": "servo"
        },
        "net": {
            "mode": "sta",
            "ip": "10.8.0.137",
            "ws_control": true,
            "ws_views": 0,
            "ws_clients": 1
        },
        "up": 1234
    })
    .to_string()
}

#[test]
fn url_parsing_and_mdns_hint() {
    let cfg = ElectronicSuckerConfig::from_url("ws://10.8.0.137/ws").unwrap();
    assert_eq!(cfg.host, "10.8.0.137");
    assert_eq!(cfg.port, 80);
    assert_eq!(cfg.control_ws_url(false), "ws://10.8.0.137/ws?role=control");
    assert_eq!(
        cfg.control_ws_url(true),
        "ws://10.8.0.137/ws?role=control&force=1"
    );
    assert_eq!(cfg.http_addr(), "10.8.0.137:80");
    assert!(!cfg.is_mdns_host());

    let mdns = ElectronicSuckerConfig::from_url("ws://sucker-d6a8.local/ws?role=control&force=1").unwrap();
    assert!(mdns.is_mdns_host());
    assert_eq!(mdns.control_ws_url(false), "ws://sucker-d6a8.local/ws?role=control");
    let err = format_connect_error(&mdns, "dns failed").to_string();
    assert!(err.contains("musl"));
    assert!(err.contains(".local"));

    // Bare IP / host[:port] inputs (from reCamera console IP field or CLI)
    let bare = ElectronicSuckerConfig::from_url("10.8.0.137").unwrap();
    assert_eq!(bare.host, "10.8.0.137");
    assert_eq!(bare.port, 80);
    assert_eq!(bare.ws_path, "/ws");
    assert_eq!(bare.control_ws_url(false), "ws://10.8.0.137/ws?role=control");

    let bare_port = ElectronicSuckerConfig::from_url(" 10.8.0.137:8080 ").unwrap();
    assert_eq!(bare_port.host, "10.8.0.137");
    assert_eq!(bare_port.port, 8080);
    assert_eq!(bare_port.control_ws_url(false), "ws://10.8.0.137:8080/ws?role=control");

    let bare_ipv6 = ElectronicSuckerConfig::from_url("[::1]:8080").unwrap();
    assert_eq!(bare_ipv6.host, "::1");
    assert_eq!(bare_ipv6.port, 8080);
    assert_eq!(bare_ipv6.http_host_header(), "[::1]:8080");

    let bare_ipv6_default = ElectronicSuckerConfig::from_url("[::1]").unwrap();
    assert_eq!(bare_ipv6_default.port, 80);
    assert_eq!(bare_ipv6_default.http_host_header(), "[::1]");

    let bare_mdns = ElectronicSuckerConfig::from_url("sucker-d6a8.local").unwrap();
    assert!(bare_mdns.is_mdns_host());
    assert_eq!(bare_mdns.control_ws_url(false), "ws://sucker-d6a8.local/ws?role=control");

    for bad in [
        "",
        "   ",
        "ws://",
        "http://10.8.0.137",
        "wss://10.8.0.137/ws",
        "10.8.0.137 extra",
        "10.8.0.137/ws extra",
        "10.8.0.137/ws\r\nX-Injected: 1",
        "10.8.0.137:80:80",
        "::1",
        ":80",
        "[]:80",
        "10.8.0.137:0",
        "10.8.0.137:abc",
    ] {
        assert!(
            ElectronicSuckerConfig::from_url(bad).is_err(),
            "expected error for invalid endpoint '{bad}'"
        );
    }
}

#[test]
fn flat_integer_frame_encoding_never_emits_floats() {
    let pick_all = encode_pick_frame(1, EndEffectorZone::All, Some(0)).unwrap();
    assert_eq!(pick_all, r#"{"id":1,"cmd":"pick","ch":"all","ms":0}"#);
    assert!(!pick_all.contains('.'));
    assert!(pick_all.len() <= MAX_WIRE_FRAME_BYTES);

    let pick_z1 = encode_pick_frame(2, EndEffectorZone::Zone(1), None).unwrap();
    assert_eq!(pick_z1, r#"{"id":2,"cmd":"pick","ch":1}"#);

    let drop_z2 = encode_drop_frame(3, EndEffectorZone::Zone(2), Some(0)).unwrap();
    // drop ms clamped >= 1
    assert_eq!(drop_z2, r#"{"id":3,"cmd":"drop","ch":2,"ms":1}"#);

    assert!(matches!(
        encode_pick_frame(4, EndEffectorZone::Zone(3), Some(0)),
        Err(EndEffectorError::InvalidZone(_))
    ));
}

#[tokio::test]
async fn ws_handshake_pick_drop_and_keepalive_only_when_pumping() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let ping_count = Arc::new(AtomicUsize::new(0));
    let ping_count_srv = ping_count.clone();

    let server = tokio::spawn(async move {
        let (stream, _) = listener.accept().await.unwrap();
        let mut captured_uri = String::new();
        let mut ws = accept_hdr_async(stream, |req: &Request, resp: Response| {
            captured_uri = req.uri().to_string();
            Ok(resp)
        })
        .await
        .unwrap();
        assert_eq!(captured_uri, "/ws?role=control");

        ws.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into()))
            .await
            .unwrap();
        ws.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into()))
            .await
            .unwrap();

        while let Some(Ok(TungMessage::Text(txt))) = ws.next().await {
            let v: serde_json::Value = serde_json::from_str(txt.as_str()).unwrap();
            let id = v["id"].as_u64().unwrap();
            match v["cmd"].as_str().unwrap() {
                "pick" => {
                    assert_eq!(v["ch"], "all");
                    assert_eq!(v["ms"], 0);
                    ws.send(TungMessage::Text(format!(r#"{{"id":{id},"ok":"pick"}}"#).into()))
                        .await
                        .unwrap();
                    ws.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into()))
                        .await
                        .unwrap();
                }
                "ping" => {
                    ping_count_srv.fetch_add(1, Ordering::SeqCst);
                    ws.send(TungMessage::Text(format!(r#"{{"id":{id},"ok":"ping","up":2000}}"#).into()))
                        .await
                        .unwrap();
                }
                "drop" => {
                    assert_eq!(v["ch"], 1);
                    assert_eq!(v["ms"], 800);
                    ws.send(TungMessage::Text(format!(r#"{{"id":{id},"ok":"drop"}}"#).into()))
                        .await
                        .unwrap();
                    ws.send(TungMessage::Text(state_json([0, 0], [1, 0], false, None).into()))
                        .await
                        .unwrap();
                }
                _ => {}
            }
        }
    });

    let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
    cfg.keepalive_interval = Duration::from_millis(60);
    let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
    let mut rx = adapter.state_watch();

    // Wait until Ready
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();

    // Idle: must NOT feed watchdog
    tokio::time::sleep(Duration::from_millis(160)).await;
    assert_eq!(ping_count.load(Ordering::SeqCst), 0);

    // Engage all zones continuously -> starts feeding watchdog
    adapter.engage(EndEffectorZone::All, Some(0)).await.unwrap();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.actuating_mask == 0b11))
        .await
        .unwrap()
        .unwrap();
    let st = adapter.state();
    assert!(st.vacuum);
    assert_eq!(st.vacuum_engaged, None); // open-loop, never fabricated!

    tokio::time::sleep(Duration::from_millis(180)).await;
    assert!(ping_count.load(Ordering::SeqCst) >= 1);

    // Release -> stops pumping
    adapter.release(EndEffectorZone::Zone(1), Some(800)).await.unwrap();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.actuating_mask == 0 && s.venting_mask == 0b01))
        .await
        .unwrap()
        .unwrap();

    adapter.shutdown().await;
    server.abort();
}

#[tokio::test]
async fn preemption_never_auto_steals_until_explicit_takeover() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let conn_count = Arc::new(AtomicUsize::new(0));
    let conn_count_srv = conn_count.clone();

    let server = tokio::spawn(async move {
        // Connection 1: normal handshake, then preempted
        let (stream1, _) = listener.accept().await.unwrap();
        conn_count_srv.fetch_add(1, Ordering::SeqCst);
        let mut uri1 = String::new();
        let mut ws1 = accept_hdr_async(stream1, |req: &Request, resp: Response| {
            uri1 = req.uri().to_string();
            Ok(resp)
        })
        .await
        .unwrap();
        assert_eq!(uri1, "/ws?role=control");
        ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws1.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
        tokio::time::sleep(Duration::from_millis(40)).await;
        ws1.send(TungMessage::Text(r#"{"ev":"control_preempted"}"#.into())).await.unwrap();
        let _ = ws1.close(None).await;

        // Connection 2: ONLY happens after explicit takeover() with &force=1
        let (stream2, _) = listener.accept().await.unwrap();
        conn_count_srv.fetch_add(1, Ordering::SeqCst);
        let mut uri2 = String::new();
        let mut ws2 = accept_hdr_async(stream2, |req: &Request, resp: Response| {
            uri2 = req.uri().to_string();
            Ok(resp)
        })
        .await
        .unwrap();
        assert_eq!(uri2, "/ws?role=control&force=1");
        ws2.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws2.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
        let _ = ws2.next().await;
    });

    let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
    cfg.reconnect_initial = Duration::from_millis(30);
    let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
    let mut rx = adapter.state_watch();

    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Preempted))
        .await
        .unwrap()
        .unwrap();

    // Must remain at 1 connection — NO automatic reconnect storm!
    tokio::time::sleep(Duration::from_millis(120)).await;
    assert_eq!(conn_count.load(Ordering::SeqCst), 1);
    assert!(matches!(
        adapter.engage(EndEffectorZone::All, Some(0)).await,
        Err(EndEffectorError::Preempted)
    ));

    // Explicit takeover succeeds with &force=1
    adapter.takeover().await.unwrap();
    assert_eq!(conn_count.load(Ordering::SeqCst), 2);
    assert_eq!(adapter.state().link, EndEffectorLinkState::Ready);

    adapter.shutdown().await;
    server.abort();
}

#[tokio::test]
async fn idless_invalid_json_error_fails_pending_immediately_without_hang() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();

    let server = tokio::spawn(async move {
        let (stream, _) = listener.accept().await.unwrap();
        let mut ws = tokio_tungstenite::accept_async(stream).await.unwrap();
        ws.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
        if let Some(Ok(TungMessage::Text(_))) = ws.next().await {
            // Firmware omits "id" on invalid_json
            ws.send(TungMessage::Text(r#"{"err":"invalid_json"}"#.into())).await.unwrap();
        }
        let _ = ws.next().await;
    });

    let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
    cfg.cmd_timeout = Duration::from_secs(5);
    let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
    let mut rx = adapter.state_watch();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();

    let start = tokio::time::Instant::now();
    let res = adapter.engage(EndEffectorZone::All, Some(0)).await;
    assert!(matches!(res, Err(EndEffectorError::Protocol(ref m)) if m.contains("invalid_json")));
    assert!(start.elapsed() < Duration::from_secs(1));

    adapter.shutdown().await;
    server.abort();
}

#[tokio::test]
async fn oob_http_stop_fallback_works_when_ws_unavailable() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let got_http_stop = Arc::new(AtomicBool::new(false));
    let got_http_stop_srv = got_http_stop.clone();

    let server = tokio::spawn(async move {
        loop {
            let Ok((mut stream, _)) = listener.accept().await else { break; };
            let flag = got_http_stop_srv.clone();
            tokio::spawn(async move {
                let mut buf = [0u8; 512];
                let n = stream.read(&mut buf).await.unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);
                if req.starts_with("POST /api/v1/stop HTTP/1.1") {
                    flag.store(true, Ordering::SeqCst);
                    let _ = stream
                        .write_all(b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 13\r\n\r\n{\"ok\":\"stop\"}")
                        .await;
                } else {
                    // Reject WS upgrade so adapter stays Disconnected
                    let _ = stream.write_all(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n").await;
                }
            });
        }
    });

    let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
    cfg.reconnect_initial = Duration::from_secs(10);
    let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
    tokio::time::sleep(Duration::from_millis(80)).await;

    adapter.emergency_cut().await.unwrap();
    assert!(got_http_stop.load(Ordering::SeqCst));

    adapter.shutdown().await;
    server.abort();
}

#[tokio::test]
async fn unintentional_drop_while_holding_uses_single_shot_force_reconnect() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();

    let server = tokio::spawn(async move {
        // Session 1: establish control, pump turns on, then drop TCP abruptly (no preempt event)
        let (s1, _) = listener.accept().await.unwrap();
        let mut uri1 = String::new();
        let mut ws1 = accept_hdr_async(s1, |req: &Request, resp: Response| {
            uri1 = req.uri().to_string();
            Ok(resp)
        })
        .await
        .unwrap();
        assert_eq!(uri1, "/ws?role=control");
        ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws1.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into())).await.unwrap();
        tokio::time::sleep(Duration::from_millis(30)).await;
        drop(ws1);

        // Session 2: reconnect should pass &force=1 to bypass 14 s TCP keepalive zombie slot
        let (s2, _) = listener.accept().await.unwrap();
        let mut uri2 = String::new();
        let mut ws2 = accept_hdr_async(s2, |req: &Request, resp: Response| {
            uri2 = req.uri().to_string();
            Ok(resp)
        })
        .await
        .unwrap();
        assert_eq!(uri2, "/ws?role=control&force=1");
        ws2.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws2.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into())).await.unwrap();
        let _ = ws2.next().await;
    });

    let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
    cfg.reconnect_initial = Duration::from_millis(30);
    let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
    let mut rx = adapter.state_watch();

    // Wait for session 1 Ready -> Disconnected -> session 2 Ready
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Disconnected))
        .await
        .unwrap()
        .unwrap();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();

    adapter.shutdown().await;
    server.abort();
}

#[tokio::test]
async fn idle_wifi_drop_hitting_zombie_control_busy_self_heals_without_force() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();

    let server = tokio::spawn(async move {
        // Session 1: idle Ready, then drop TCP abruptly (simulates Wi-Fi blip)
        let (s1, _) = listener.accept().await.unwrap();
        let mut ws1 = tokio_tungstenite::accept_async(s1).await.unwrap();
        ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws1.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
        tokio::time::sleep(Duration::from_millis(25)).await;
        drop(ws1);

        // Session 2: zombie TCP slot still held -> returns control_busy; MUST NOT pass force=1
        let (s2, _) = listener.accept().await.unwrap();
        let mut uri2 = String::new();
        let mut ws2 = accept_hdr_async(s2, |req: &Request, resp: Response| {
            uri2 = req.uri().to_string();
            Ok(resp)
        })
        .await
        .unwrap();
        assert_eq!(uri2, "/ws?role=control");
        ws2.send(TungMessage::Text(r#"{"err":"control_busy"}"#.into())).await.unwrap();
        let _ = ws2.close(None).await;

        // Session 3: zombie slot cleared -> automatic non-force retry self-heals to Ready!
        let (s3, _) = listener.accept().await.unwrap();
        let mut uri3 = String::new();
        let mut ws3 = accept_hdr_async(s3, |req: &Request, resp: Response| {
            uri3 = req.uri().to_string();
            Ok(resp)
        })
        .await
        .unwrap();
        assert_eq!(uri3, "/ws?role=control");
        ws3.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws3.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
        let _ = ws3.next().await;
    });

    let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
    cfg.reconnect_initial = Duration::from_millis(25);
    cfg.busy_retry_interval = Duration::from_millis(40);
    let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
    let mut rx = adapter.state_watch();

    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::ControlBusy))
        .await
        .unwrap()
        .unwrap();
    // Self-heals automatically without manual takeover()
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();

    adapter.shutdown().await;
    server.abort();
}

#[tokio::test]
async fn holding_drop_preserves_force_token_across_connect_failure() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();

    let server = tokio::spawn(async move {
        // Session 1: holding active, then abrupt drop
        let (s1, _) = listener.accept().await.unwrap();
        let mut ws1 = tokio_tungstenite::accept_async(s1).await.unwrap();
        ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws1.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into())).await.unwrap();
        tokio::time::sleep(Duration::from_millis(25)).await;
        drop(ws1);

        // Attempt 2: reject upgrade with HTTP 503 so connect_async fails (token MUST survive!)
        let (mut s2, _) = listener.accept().await.unwrap();
        let mut buf = [0u8; 512];
        let _ = s2.read(&mut buf).await;
        let _ = s2.write_all(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n").await;
        drop(s2);

        // Attempt 3: succeeds -> MUST STILL carry &force=1!
        let (s3, _) = listener.accept().await.unwrap();
        let mut uri3 = String::new();
        let mut ws3 = accept_hdr_async(s3, |req: &Request, resp: Response| {
            uri3 = req.uri().to_string();
            Ok(resp)
        })
        .await
        .unwrap();
        assert_eq!(uri3, "/ws?role=control&force=1");
        ws3.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
        ws3.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into())).await.unwrap();
        let _ = ws3.next().await;
    });

    let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
    cfg.reconnect_initial = Duration::from_millis(25);
    cfg.reclaim_force_ttl = Duration::from_secs(15);
    let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
    let mut rx = adapter.state_watch();

    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Disconnected))
        .await
        .unwrap()
        .unwrap();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();

    adapter.shutdown().await;
    server.abort();
}

#[tokio::test]
async fn link_loss_while_holding_preserves_actuation_never_sends_http_stop_and_resumes_keepalive() {
    use crate::tool_io::{ArmSafetyView, ToolIoRuntime, ToolIoSafetyConfig};

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let http_stop_count = Arc::new(AtomicUsize::new(0));
    let reconnect_pings = Arc::new(AtomicUsize::new(0));
    let drop_session1 = Arc::new(tokio::sync::Notify::new());
    let allow_reconnect = Arc::new(tokio::sync::Notify::new());

    let http_stop_srv = http_stop_count.clone();
    let reconnect_pings_srv = reconnect_pings.clone();
    let drop_session1_srv = drop_session1.clone();
    let allow_reconnect_srv = allow_reconnect.clone();

    let server = tokio::spawn(async move {
        // Session 1: accept WS, handle pick -> pump [1, 1], then abruptly drop socket on cue.
        let (s1, _) = listener.accept().await.unwrap();
        let mut ws1 = tokio_tungstenite::accept_async(s1).await.unwrap();
        ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into()))
            .await
            .unwrap();
        ws1.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into()))
            .await
            .unwrap();
        while let Some(Ok(TungMessage::Text(txt))) = ws1.next().await {
            let v: serde_json::Value = serde_json::from_str(txt.as_str()).unwrap();
            let id = v["id"].as_u64().unwrap();
            if v["cmd"] == "pick" {
                ws1.send(TungMessage::Text(format!(r#"{{"id":{id},"ok":"pick"}}"#).into()))
                    .await
                    .unwrap();
                ws1.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into()))
                    .await
                    .unwrap();
                break;
            }
        }
        drop_session1_srv.notified().await;
        drop(ws1);

        // Hold off reconnect while test checks disconnected E-Stop behavior, observing any HTTP stop.
        let gate = allow_reconnect_srv.notified();
        tokio::pin!(gate);
        loop {
            tokio::select! {
                _ = &mut gate => break,
                accepted = listener.accept() => {
                    let Ok((mut stream, _)) = accepted else { break; };
                    let mut buf = [0u8; 512];
                    let n = stream.read(&mut buf).await.unwrap_or(0);
                    let req = String::from_utf8_lossy(&buf[..n]);
                    if req.starts_with("POST /api/v1/stop HTTP/1.1") {
                        http_stop_srv.fetch_add(1, Ordering::SeqCst);
                        let _ = stream
                            .write_all(b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 13\r\n\r\n{\"ok\":\"stop\"}")
                            .await;
                    } else {
                        let _ = stream
                            .write_all(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n")
                            .await;
                    }
                }
            }
        }

        // Session 2: accept reconnect, report pump still ON, count resumed keepalive pings.
        let (s2, _) = listener.accept().await.unwrap();
        let mut ws2 = tokio_tungstenite::accept_async(s2).await.unwrap();
        ws2.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into()))
            .await
            .unwrap();
        ws2.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into()))
            .await
            .unwrap();
        while let Some(Ok(TungMessage::Text(txt))) = ws2.next().await {
            let v: serde_json::Value = serde_json::from_str(txt.as_str()).unwrap();
            let id = v["id"].as_u64().unwrap();
            if v["cmd"] == "ping" {
                reconnect_pings_srv.fetch_add(1, Ordering::SeqCst);
                let _ = ws2
                    .send(TungMessage::Text(format!(r#"{{"id":{id},"ok":"ping","up":3000}}"#).into()))
                    .await;
            }
        }
    });

    let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
    cfg.keepalive_interval = Duration::from_millis(50);
    cfg.reconnect_initial = Duration::from_millis(40);
    cfg.reconnect_max = Duration::from_millis(60);
    let adapter = Arc::new(ElectronicSuckerWsAdapter::spawn(cfg));
    let rt = ToolIoRuntime::new(adapter.clone(), ToolIoSafetyConfig::default());
    let mut rx = adapter.state_watch();

    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();
    rt.engage(EndEffectorZone::All, Some(0)).await.unwrap();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.actuating_mask == 0b11))
        .await
        .unwrap()
        .unwrap();

    // Trigger abrupt link drop now that holding state is observed.
    drop_session1.notify_one();
    tokio::time::timeout(
        Duration::from_secs(2),
        rx.wait_for(|s| s.link == EndEffectorLinkState::Disconnected),
    )
    .await
    .unwrap()
    .unwrap();

    // Link loss MUST preserve commanded actuation as unknown/holding (NOT idle).
    let dropped_st = adapter.state();
    assert_eq!(dropped_st.actuating_mask, 0b11, "disconnect must preserve actuating_mask");
    assert!(dropped_st.is_holding_output(), "disconnect must remain holding, not idle");

    // E-Stop while disconnected MUST enter BoundedRetention, NOT latch Released or fire HTTP stop!
    let estop_view = ArmSafetyView {
        e_stop_latched: true,
        is_torqued: true,
        ..Default::default()
    };
    rt.step_interlock(estop_view, std::time::Instant::now()).await;
    assert_eq!(
        http_stop_count.load(Ordering::SeqCst),
        0,
        "link loss + E-Stop while holding must NEVER trigger OOB HTTP stop"
    );
    assert!(
        rt.observation().retention_active,
        "must enter BoundedRetention rather than latching Released on link drop"
    );

    // Allow reconnect -> keepalive MUST resume automatically for zones commanded ON.
    allow_reconnect.notify_one();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
        .await
        .unwrap()
        .unwrap();
    tokio::time::sleep(Duration::from_millis(160)).await;
    assert!(
        reconnect_pings.load(Ordering::SeqCst) >= 1,
        "keepalive must resume on reconnect while holding"
    );

    rt.shutdown().await;
    server.abort();
}
