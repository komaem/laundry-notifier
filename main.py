# 洗濯終了ノーティファイア v2.33（ディープスリープ版）
# 対象: LCD破損した Waveshare ESP32-S3-Touch-LCD-2（ヘッドレス）
#
# 普段はディープスリープし、タイマー起床で内蔵 QMI8658 の振動だけを見る。
#   待機中（IDLE）: 2分間隔で起床し5秒サンプル。振動を見たら
#     「見張り（WATCH）」へ移る
#   見張り（WATCH）: 1分間隔で起床する。10分の間に振動を
#     もう一度見たら「運転中（RUNNING）」と確定し、開始を通知する。
#     10分間振動がなければ単発の揺れとして待機（2分間隔）へ戻る
#   運転中（RUNNING）: 1分間隔で起床。脱水区間の並びが
#     学習済みプロファイル（PROFILES）の最終脱水と合ったら
#     最終脱水と確定し、その後に「振動なし」が QUIET_CHECKS 回
#     連続したら終了と判定する。コースの宣言は要らない。
#     どのプロファイルとも合わない場合（未学習のコース）は、
#     静止が FALLBACK_QUIET 回連続したら遅れて終了と判定する。
#     ただし8分以上続く脱水は、プロファイルに合わなくても
#     最終脱水とみなす
#   終了時: Wi-Fi を入れて ntfy へ通知し、待機（2分間隔）へ戻る
#   終了通知には「取り出した」ボタンを付ける。通知後は
#   REMIND 状態で REMIND_MIN 分、ボタンの確認（別トピックへの
#   投稿）を待ち、確認がなければ取り出しリマインドを送る
# 状態は RTC メモリに保持し、ディープスリープをまたいで継続する。
#
# 設定と学習（v2.33）:
#   電源投入直後の SETUP_S 秒だけ設定ページを開く。Wi-Fi 未設定なら
#   基板自身がアクセスポイント（laundry-setup）になる。設定ページで
#   Wi-Fi と ntfy トピックを設定し、「計測を開始」を押すと、その
#   洗濯を記録してプロファイルを作り、保存して監視に戻る。
#   何もしなければ設定ページは閉じ、通常の監視に入る。
#   設定は config_local.json、プロファイルは profiles.json に保存する。
#   どちらもなければ、config_laundry.py と内蔵プロファイルを使う。

import json
import math
import os
import socket
import ssl
import time

import machine
import network

try:
    import config_laundry as cfg
except ImportError:
    # 公開先など config_laundry.py がない基板でも、初期値で
    # 設定ページまで進めるようにする。設定は設定ページから入れる
    class _Cfg:
        pass
    cfg = _Cfg()
    cfg.VIB_ON = 0.006
    cfg.SPIN_ON = 0.010
    cfg.QUIET_CHECKS = 5
    cfg.SAMPLE_S = 5
    cfg.RUNNING_SLEEP_S = 60
    cfg.PENDING_MAX = 10
    cfg.STAY_AWAKE = False
for _k, _v in (("VIB_ON", 0.006), ("SPIN_ON", 0.010),
               ("QUIET_CHECKS", 5), ("SAMPLE_S", 5),
               ("RUNNING_SLEEP_S", 60), ("PENDING_MAX", 10),
               ("STAY_AWAKE", False)):
    if not hasattr(cfg, _k):
        setattr(cfg, _k, _v)
from qmi8658 import QMI8658

SAMPLE_MS = 50
LOG_FILE = "laundry_log.txt"
LOG_MAX = 32768  # ログファイルの上限（超えたら作り直す）

# v2.33 の判定値（config_laundry.py に同名があればそちらを優先）
STANDBY_S = getattr(cfg, "STANDBY_S", 120)      # 待機の起床間隔（秒）。
# config の旧 STANDBY_SLEEP_S（600）は使わない。10分間隔では
# 最終脱水の後半に初めて当たって確定できない場合があるため
WATCH_S = getattr(cfg, "WATCH_S", 600)          # 見張りの長さ（秒）
WATCH_ACTIVE_MIN = getattr(cfg, "WATCH_ACTIVE_MIN", 2)  # 運転中と確定する振動の回数
# 学習済みプロファイル。計測記録から作るデータで、判定の規則は
# 共通。機種やコースが変わったら、計測し直してここを差し替える。
#   bursts: 脱水区間の長さ（秒）の並び。最後が最終脱水
#   final_offset: 最初の脱水区間の開始から最終脱水の開始まで（秒）
# 実測: 標準 2026-12-13（87/138/609秒）、
#       おいそぎ 2026-12-15（195/258秒）。
# おいそぎは途中と最終の長さの差が小さい（195対258秒）ため、
# 長さ単独ではなく final_offset との組み合わせで判定する
PROFILES = getattr(cfg, "PROFILES", [
    {"name": "標準", "bursts": [87, 138, 609], "final_offset": 769},
    {"name": "おいそぎ", "bursts": [195, 258], "final_offset": 523},
])
GENERIC_FINAL_S = getattr(cfg, "GENERIC_FINAL_S", 480)  # これ以上続く脱水は最終とみなす

SETUP_S = getattr(cfg, "SETUP_S", 300)  # 電源投入後に設定ページを開く秒数
SETTINGS_FILE = "config_local.json"
PROFILES_FILE = "profiles.json"
CAPTURE_FILE = "wash_capture.txt"


def _load_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except Exception:
        return None


def _save_json(path, obj):
    with open(path, "w") as f:
        json.dump(obj, f)


def load_settings():
    """Wi-Fi と ntfy トピック。config_local.json があれば優先し、
    なければ config_laundry.py の値を使う（従来運用からの移行）。"""
    st = {"wifi_ssid": getattr(cfg, "WIFI_SSID", ""),
          "wifi_pass": getattr(cfg, "WIFI_PASS", ""),
          "ntfy_topic": getattr(cfg, "NTFY_TOPIC", ""),
          "i2c_sda": getattr(cfg, "I2C_SDA", 48),
          "i2c_scl": getattr(cfg, "I2C_SCL", 47),
          "sensor_addr": getattr(cfg, "SENSOR_ADDR", 0x6B),
          "bl_pin": getattr(cfg, "BL_PIN", 1),
          "sensor_type": getattr(cfg, "SENSOR_TYPE", "QMI8658"),
          "capture_quiet_min": getattr(cfg, "CAPTURE_QUIET_MIN", 20)}
    saved = _load_json(SETTINGS_FILE)
    if isinstance(saved, dict):
        for k in st:
            if saved.get(k) not in (None, ""):
                st[k] = saved[k]
    try:
        if int(st["sensor_addr"]) not in (0x68, 0x69, 0x6A, 0x6B):
            st["sensor_addr"] = 0x6B
    except Exception:
        st["sensor_addr"] = 0x6B
    return st


SETTINGS = load_settings()


def load_profiles():
    saved = _load_json(PROFILES_FILE)
    if isinstance(saved, list) and saved:
        return saved
    return PROFILES


ACTIVE_PROFILES = load_profiles()
SETUP_AP = False  # 設定ページをアクセスポイントで開いているか
RUNNING_MAX_S = getattr(cfg, "RUNNING_MAX_S", 180 * 60)  # 運転中の上限（安全弁）


def log(msg):
    """REPL とファイルの両方へ出す。ファイル側は後から読み返せる
    ように残す（実地テストの後追い用）。"""
    print(msg)
    try:
        import os

        try:
            if os.stat(LOG_FILE)[6] > LOG_MAX:
                os.remove(LOG_FILE)
        except OSError:
            pass
        with open(LOG_FILE, "a") as f:
            f.write(msg + "\n")
    except Exception:
        pass


def lights_out():
    """バックライトを消灯し、ディープスリープ中も保持する。
    この基板で制御可能な発光はバックライトのみ（電源LEDは回路直結で制御不可）。"""
    if SETTINGS["bl_pin"] is None or int(SETTINGS["bl_pin"]) < 0:
        return
    try:
        bl = machine.Pin(int(SETTINGS["bl_pin"]), machine.Pin.OUT, value=0)
        try:
            bl.hold(True)
        except Exception:
            pass
        try:
            import esp32

            esp32.gpio_deep_sleep_hold(True)
        except Exception:
            pass
    except Exception:
        pass


def load_state(rtc):
    """RTC メモリから状態を読む。
    形式: 状態:静止回数:脱水フラグ:開始時刻:脱水開始時刻:
          最終脱水確定:最後の脱水時刻:振動回数:最初の脱水時刻
    旧形式（途中まで）も読める。"""
    try:
        parts = rtc.memory().decode().split(":")
        if parts[0] in ("IDLE", "WATCH", "RUNNING", "PENDING", "REMIND"):
            nums = [int(x) for x in parts[1:]]
            nums += [0] * (8 - len(nums))
            return (parts[0],) + tuple(nums[:8])
    except Exception:
        pass
    return "IDLE", 0, 0, 0, 0, 0, 0, 0, 0


def save_state(rtc, name, num, spin=0, t0=0, spin_t0=0, final=0,
               last_spin=0, active_n=0, first_burst=0):
    rtc.memory(("%s:%d:%d:%d:%d:%d:%d:%d:%d"
                % (name, num, spin, t0, spin_t0, final, last_spin,
                   active_n, first_burst)).encode())


def track_spin(level, spin, spin_t0, final, last_spin, first_burst):
    """脱水レベルの振動の継続を追い、最終脱水かどうかを判定する。
    1分間隔の起床で測るため、継続秒数は最初と最後に見た時刻の
    差で数える。起床を1回飛ばす程度の途切れ（150秒以内）は
    継続とみなす。

    最終脱水の確定は、現在の脱水区間が学習済みプロファイルの
    最終脱水と合うとき。合うとは、区間の開始が最初の脱水から
    final_offset 秒前後で、かつ最終脱水の長さの6割以上続いた
    こと。8分以上続く脱水はプロファイルによらず最終とみなす。
    final には合ったプロファイルの番号+1（汎用判定は99）を入れる。"""
    if level < cfg.SPIN_ON:
        return spin, spin_t0, final, last_spin, first_burst
    now = int(time.time())
    if not spin_t0 or now - last_spin > 150:
        spin_t0 = now
        if not first_burst:
            first_burst = now
    dur = now - spin_t0
    if not final:
        if dur >= GENERIC_FINAL_S:
            final = 99
        else:
            offset = spin_t0 - first_burst
            for i, prof in enumerate(ACTIVE_PROFILES):
                tol = max(180, prof["final_offset"] * 35 // 100)
                if (abs(offset - prof["final_offset"]) <= tol
                        and dur >= prof["bursts"][-1] * 6 // 10):
                    final = i + 1
                    break
    return 1, spin_t0, final, now, first_burst


def finish_ready(quiet, final, t0):
    """終了と判定できるか。最終脱水を確定した後は静止
    QUIET_CHECKS 回。確定できていない場合は、開始から
    FALLBACK_MIN 分を超え、静止が FALLBACK_QUIET 回連続した
    ときだけ（保険）。"""
    if final:
        return quiet >= cfg.QUIET_CHECKS
    # 未学習のコース向けの保険: 長い静けさで遅れて判定する
    return quiet >= getattr(cfg, "FALLBACK_QUIET", 15)


def step(state, quiet, spin, t0, spin_t0, final, last_spin, active_n,
         first_burst, level):
    """1回分のサンプルで状態を進める。通知や保存は呼び出し側。
    戻り値: (状態, 静止回数, 脱水フラグ, 開始時刻, 脱水開始時刻,
             最終脱水確定, 最後の脱水時刻, 振動回数, 最初の脱水時刻,
             出来事)
    出来事は "start"（運転中と確定）/ "finish"（終了と判定）/
    "expire"（見張り・上限切れで待機へ）/ None。"""
    now = int(time.time())
    active = level > cfg.VIB_ON
    if state == "IDLE":
        if not active:
            return state, 0, 0, 0, 0, 0, 0, 0, 0, None
        spin, spin_t0, final, last_spin, first_burst = track_spin(
            level, 0, 0, 0, 0, 0)
        return ("WATCH", 0, spin, now, spin_t0, final, last_spin, 1,
                first_burst, None)
    # WATCH / RUNNING
    if not t0:
        t0 = now
    spin, spin_t0, final, last_spin, first_burst = track_spin(
        level, spin, spin_t0, final, last_spin, first_burst)
    if active:
        active_n += 1
        quiet = 0
    else:
        quiet += 1
    event = None
    if state == "WATCH" and active_n >= WATCH_ACTIVE_MIN:
        state = "RUNNING"
        event = "start"
    elif state == "WATCH" and now - t0 >= WATCH_S:
        return "IDLE", 0, 0, 0, 0, 0, 0, 0, 0, "expire"
    if state == "RUNNING" and finish_ready(quiet, final, t0):
        event = "finish"
    elif state == "RUNNING" and now - t0 > RUNNING_MAX_S:
        return "IDLE", 0, 0, 0, 0, 0, 0, 0, 0, "expire"
    return (state, quiet, spin, t0, spin_t0, final, last_spin,
            active_n, first_burst, event)


def connect_wifi():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        log("wifi: connecting...")
        wlan.connect(SETTINGS["wifi_ssid"], SETTINGS["wifi_pass"])
        for _ in range(40):
            if wlan.isconnected():
                break
            time.sleep_ms(500)
    if wlan.isconnected():
        log("wifi: connected %s" % (wlan.ifconfig(),))
    else:
        # status の目安: 201=APが見つからない 202=パスワード違い
        # 203=接続失敗
        log("wifi: failed status=%s" % wlan.status())
    return wlan


def notify_ntfy(text="洗濯が終わりました", ack_token=None):
    body = text.encode("utf-8")
    host = "ntfy.sh"
    actions = ""
    if ack_token:
        # 終了通知に「取り出した」ボタンを付ける。押すと確認用
        # トピックへ ack_token が投稿され、基板はそれを見て
        # リマインドを取りやめる
        actions = (
            "Actions: http, 取り出した, https://ntfy.sh/%s-ack, "
            "method=POST, body=%s, clear=true\r\n"
            % (SETTINGS["ntfy_topic"], ack_token))
    req = (
        "POST /%s HTTP/1.1\r\nHost: %s\r\nContent-Type: text/plain; charset=utf-8\r\n"
        "Priority: 4\r\n%sContent-Length: %d\r\nConnection: close\r\n\r\n"
        % (SETTINGS["ntfy_topic"], host, actions, len(body))
    ).encode("utf-8") + body
    addr = socket.getaddrinfo(host, 443)[0][-1]
    s = socket.socket()
    s.settimeout(15)
    s.connect(addr)
    s = ssl.wrap_socket(s, server_hostname=host)
    s.write(req)
    line = s.readline()
    log("notify: resp %s" % (line,))
    s.close()
    return bool(line and b"200" in line)


def ack_token_of(t0):
    """洗濯1回ごとの確認トークン（開始時刻から作る）"""
    return "t%d" % t0


def fetch_ack(token):
    """確認用トピックに token の投稿があるか（＝ボタンが押されたか）。
    通信に失敗したら False（確認なし扱いで続行する）。"""
    try:
        host = "ntfy.sh"
        addr = socket.getaddrinfo(host, 443)[0][-1]
        s = socket.socket()
        s.settimeout(15)
        s.connect(addr)
        s = ssl.wrap_socket(s, server_hostname=host)
        s.write(("GET /%s-ack/raw?poll=1 HTTP/1.0\r\nHost: %s\r\n\r\n"
                 % (SETTINGS["ntfy_topic"], host)).encode())
        data = b""
        while True:
            chunk = s.recv(1024)
            if not chunk:
                break
            data += chunk
        s.close()
        return token.encode() in data
    except Exception as e:
        log("ack check error: %r" % e)
    return False


def enter_remind(rtc, t0):
    """終了通知の直後に入る。num には通知した時刻を持たせる"""
    save_state(rtc, "REMIND", int(time.time()), 0, t0)
    return getattr(cfg, "REMIND_POLL_S", 300)


def make_profile(samples, name):
    """計測記録 [(経過秒, レベル), ...] からプロファイルを作る。
    脱水レベルの区間を、120秒以内の途切れは継続としてまとめる。
    区間がなければ None。"""
    bursts = []
    cur = None
    for t, level in samples:
        if level >= cfg.SPIN_ON:
            if cur is None:
                cur = [t, t]
            elif t - cur[1] > 120:
                bursts.append(cur)
                cur = [t, t]
            else:
                cur[1] = t
    if cur:
        bursts.append(cur)
    if not bursts:
        return None
    return {"name": name or "コース%d" % (len(ACTIVE_PROFILES) + 1),
            "bursts": [b[1] - b[0] for b in bursts],
            "final_offset": bursts[-1][0] - bursts[0][0]}


def _urldecode(text):
    text = text.replace("+", " ")
    out = bytearray()
    i = 0
    while i < len(text):
        if text[i] == "%" and i + 2 < len(text):
            try:
                out.append(int(text[i + 1:i + 3], 16))
                i += 3
                continue
            except ValueError:
                pass
        out.extend(text[i].encode())
        i += 1
    return out.decode("utf-8", "replace")


def parse_form(body):
    form = {}
    for pair in body.split("&"):
        if "=" in pair:
            k, v = pair.split("=", 1)
            form[_urldecode(k)] = _urldecode(v)
    return form


def _esc(text):
    return (str(text).replace("&", "&amp;").replace("<", "&lt;")
            .replace(">", "&gt;").replace('"', "&quot;"))



def make_imu():
    """設定のピンとアドレスでセンサーを開く。失敗したら例外。"""
    i2c = machine.I2C(0, sda=machine.Pin(int(SETTINGS["i2c_sda"])),
                      scl=machine.Pin(int(SETTINGS["i2c_scl"])),
                      freq=400000)
    if SETTINGS.get("sensor_type") == "BMI270":
        from bmi270 import BMI270
        return BMI270(i2c, addr=int(SETTINGS["sensor_addr"]))
    return QMI8658(i2c, addr=int(SETTINGS["sensor_addr"]))


def _pin_select(name, current, allow_none=False):
    opts = ""
    values = ([-1] if allow_none else []) + list(range(49))
    for v in values:
        label = "無効" if v < 0 else "GPIO%d" % v
        sel = " selected" if v == int(current) else ""
        opts += '<option value="%d"%s>%s</option>' % (v, sel, label)
    return '<select name="%s">%s</select>' % (name, opts)


def _sensor_select():
    opts = ""
    for v in ("QMI8658", "BMI270"):
        sel = " selected" if v == SETTINGS.get("sensor_type") else ""
        opts += '<option value="%s"%s>%s</option>' % (v, sel, v)
    return '<select name="sensor_type">%s</select>' % opts


def _addr_select(current):
    opts = ""
    for v in (0x68, 0x69, 0x6A, 0x6B):
        sel = " selected" if v == int(current) else ""
        opts += '<option value="%02x"%s>0x%02X</option>' % (v, sel, v)
    return '<select name="sensor_addr">%s</select>' % opts


def _quiet_min():
    try:
        return max(5, int(SETTINGS.get("capture_quiet_min", 20)))
    except Exception:
        return 20


def _quiet_select():
    opts = ""
    for v in (10, 15, 17, 20, 30, 45, 60):
        sel = " selected" if v == _quiet_min() else ""
        opts += '<option value="%d"%s>%d分</option>' % (v, sel, v)
    return '<select name="capture_quiet_min">%s</select>' % opts


def _learn_wait_text():
    if SETTINGS["ntfy_topic"] and SETTINGS["wifi_ssid"]:
        return ("洗濯が終わった後も、学習完了の通知が来るまで"
                "電源を切らないでください。終了から%d分ほどかかります。"
                % _quiet_min())
    return ("通知先またはWi-Fiが未設定のため、学習完了の通知は届きません。"
            "洗濯が終わった後も%d分ほど電源を切らず、その後、"
            % _quiet_min() +
            "電源を入れ直して設定ページの学習済みプロファイルで"
            "確認してください。")


def setup_page(msg="", sensor_msg=""):
    prof_rows = ""
    for i, prof in enumerate(ACTIVE_PROFILES):
        prof_rows += (
            "<li>%s（脱水 %s 秒）"
            '<form method="post" action="/delete" style="display:inline">'
            '<input type="hidden" name="index" value="%d">'
            '<button type="submit">削除</button></form></li>'
            % (_esc(prof.get("name", "?")),
               "/".join(str(b) for b in prof.get("bursts", [])), i))
    if not prof_rows:
        prof_rows = "<li>まだありません。計測してください</li>"
    first_steps = ""
    if SETUP_AP:
        first_steps = (
            "<h2>初回設定の手順</h2><ol>"
            "<li>家庭のWi-FiのSSIDとパスワードを入れる</li>"
            "<li>ntfyトピックを自動生成する（または自分で決めた名前を入れる）</li>"
            "<li>保存する。トピック名を控えておく</li>"
            "<li>スマホを家庭のWi-Fiに戻し、下の「通知の確認」の手順でトピックを購読する</li>"
            "<li>基板の電源を入れ直す。家庭のWi-Fiに接続し、設定ページのURLが通知で届く</li>"
            "<li>届いたURLを開き、テスト通知を送って確認する</li>"
            "</ol><p>このアクセスポイントに接続している間はインターネットに"
            "つながらないため、購読はスマホを家庭のWi-Fiに戻してから"
            "行ってください。設定ページは電源投入後約5分で閉じます。"
            "間に合わなければ、電源を入れ直せばもう一度開きます。</p>")
    topic = SETTINGS["ntfy_topic"]
    topic_link = ('<a href="https://ntfy.sh/%s">https://ntfy.sh/%s</a>'
                  % (_esc(topic), _esc(topic))) if topic else "未設定"
    html = (
        '<!DOCTYPE html><html><head><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width,initial-scale=1">'
        "<title>洗濯通知機 設定</title>" + "<style>body{max-width:640px;margin:0 auto;padding:16px;font-family:sans-serif;line-height:1.6;font-size:17px}input,select,button{font-size:17px;padding:8px;margin:4px 0}button{min-height:44px}h1{font-size:26px}h2{font-size:21px}li{margin:6px 0}</style>" + "</head><body>"
        "<h1>洗濯通知機 設定</h1>"
        '<p id="msg">%s</p>'
        "<script>setTimeout(function(){var e=document.getElementById('msg');"
        "if(e)e.style.display='none';},3000);</script>"
        "%s"
        "<h2>Wi-Fi と通知先</h2>"
        '<form method="post" action="/save">'
        'SSID <input name="wifi_ssid" value="%s"><br>'
        'パスワード <input name="wifi_pass" type="password" value="%s"><br>'
        'ntfy トピック <input name="ntfy_topic" value="%s" size="32"><br>'
        '<button type="submit">保存</button> '
        '<button type="submit" formaction="/newtopic">'
        'トピックを自動生成</button></form>'
        "<p>スマホの ntfy アプリで購読する先: %s</p>"
        '<form method="post" action="/test">'
        '<button type="submit">テスト通知を送る</button></form>'
        "<h3>通知の確認</h3><ol>"
        "<li>スマホに ntfy アプリを入れる（App Store / Google Play で「ntfy」）</li>"
        "<li>アプリを開き、＋ボタン（購読を追加）を押す</li>"
        "<li>トピック名に上のトピックをそのまま入れる。"
        "購読先リンクを開いてもよい。サーバーは既定の ntfy.sh のまま</li>"
        "<li>購読したら、このページの「テスト通知を送る」を押す</li>"
        "<li>スマホに「洗濯通知機のテスト通知です」が届けば完了</li>"
        "</ol><p>届かない場合は、トピック名が基板とスマホで同じか、"
        "スマホの通知許可がオンか、基板が家庭のWi-Fiに接続できて"
        "いるかを確認してください。トピック名は推測されにくい名前に"
        "してください。知っている人は誰でも通知を受け取れます。</p>"
        "<h2>センサーの配線</h2>"
        '<form method="post" action="/save">'
        'センサー %s SDA %s SCL %s アドレス %s バックライト %s'
        '<button type="submit">保存</button></form>'
        '<form method="post" action="/sensortest">'
        '<button type="submit">センサーをテスト</button></form>'
        "<p>基板を静かに置いた状態で押してください。加速度と振動"
        "レベルが表示されれば、配線と設定が合っています。"
        "静止時のレベルは約0.002です。基板を揺らしながら押すと"
        "レベルが大きくなります。</p>"
        "<p><b>%s</b></p>" 
        "<h2>コースの学習</h2>"
        '<form method="post" action="/save">'
        '計測終了までの待ち時間 %s'
        '<button type="submit">保存</button></form>'
        "<p>洗濯が終わったと判断するまでの、振動のない時間です。"
        "既定は20分です。短くすると待ち時間は減りますが、"
        "途中のすすぎで計測を終えてしまう危険が増えます。</p>"
        "<p>ボタンを押してから、そのコースで洗濯を開始してください。"
        "終わるまで記録し、プロファイルを作って保存します。"
        "計測中は終了通知は出ません。" + _learn_wait_text() + "</p>"
        '<form method="post" action="/learn">'
        'コース名（任意） <input name="name">'
        '<button type="submit">計測を開始</button></form>'
        "<h2>学習済みプロファイル</h2><ul>%s</ul>"
        '<form method="post" action="/monitor">'
        '<button type="submit">設定を終えて監視に入る</button></form>'
        '<p>設定を保存した後に押すと、設定ページを閉じて、'
        'すぐに洗濯の監視に入ります。保存していない変更は保存されません。'
        '押さなくても、操作がなければ約5分で自動的に閉じて監視に入ります。'
        'もう一度設定ページを開くときは、基板の電源を入れ直してください。</p>'
        "</body></html>")
    return html % (_esc(msg), first_steps, _esc(SETTINGS["wifi_ssid"]),
                   _esc(SETTINGS["wifi_pass"]), _esc(topic),
                   topic_link, _sensor_select(),
                   _pin_select("i2c_sda", SETTINGS["i2c_sda"]),
                   _pin_select("i2c_scl", SETTINGS["i2c_scl"]),
                   _addr_select(SETTINGS["sensor_addr"]),
                   _pin_select("bl_pin", SETTINGS["bl_pin"], True),
                   _esc(sensor_msg), _quiet_select(), prof_rows)


def _http_reply(conn, body):
    conn.write(("HTTP/1.1 200 OK\r\nContent-Type: text/html; "
                "charset=utf-8\r\nConnection: close\r\n\r\n"
                ).encode() + body.encode())


def run_capture(imu, name):
    """洗濯1回ぶんを1秒ごとに記録し、プロファイルを作って保存する。
    最初の脱水を見た後、設定した時間だけ静かで終了。脱水が30分なければ中止。
    記録中は起きたまま（洗濯の間だけ）。終わったら監視へ戻る。"""
    log("capture start name=%s" % name)
    samples = []
    t0 = time.time()
    last_spin = None
    try:
        f = open(CAPTURE_FILE, "w")
    except Exception:
        f = None
    while True:
        t = int(time.time() - t0)
        level = sample_level_s(imu, 1)
        samples.append((t, level))
        if f:
            f.write("%d %.4f\n" % (t, level))
        if t >= 30 and level >= cfg.SPIN_ON:
            last_spin = t
        if last_spin is not None and t - last_spin >= _quiet_min() * 60:
            break
        if last_spin is None and t >= 30 * 60:
            break
        if t >= 3 * 3600:
            break
    if f:
        f.close()
    prof = make_profile([(t, lv) for t, lv in samples if t >= 30], name)
    if prof is None:
        log("capture: no spin found")
        return None
    for i, old in enumerate(ACTIVE_PROFILES):
        if old.get("name") == prof["name"]:
            ACTIVE_PROFILES[i] = prof
            break
    else:
        ACTIVE_PROFILES.append(prof)
    _save_json(PROFILES_FILE, ACTIVE_PROFILES)
    log("capture done profile=%s" % (prof,))
    return prof


def run_setup_window(rtc):
    """電源投入直後だけ開く設定ページ。Wi-Fi 設定があれば家庭内
    Wi-Fi で、なければアクセスポイント laundry-setup で開く。
    SETUP_S 秒操作がなければ閉じて監視に入る。"""
    wlan = network.WLAN(network.STA_IF)
    ap = network.WLAN(network.AP_IF)
    ip = None
    if SETTINGS["wifi_ssid"]:
        wlan.active(True)
        if not wlan.isconnected():
            wlan.connect(SETTINGS["wifi_ssid"], SETTINGS["wifi_pass"])
            for _ in range(20):
                if wlan.isconnected():
                    break
                time.sleep_ms(500)
        if wlan.isconnected():
            ip = wlan.ifconfig()[0]
    global SETUP_AP
    if ip is None:
        SETUP_AP = True
        ap.active(True)
        ap.config(essid="laundry-setup")
        ip = ap.ifconfig()[0]
        log("setup: AP laundry-setup http://%s/" % ip)
    else:
        log("setup: http://%s/" % ip)
        if SETTINGS["ntfy_topic"]:
            # 基板のIPアドレスが分からない利用者向けに、設定ページの
            # URLを通知で知らせる
            try:
                notify_ntfy("洗濯通知機の設定ページ: http://%s/" % ip)
            except Exception as e:
                log("setup url notify error: %r" % e)
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", 80))
    srv.listen(5)
    srv.settimeout(0.5)
    deadline = time.time() + SETUP_S
    msg = "設定ページは約%d秒で自動的に閉じます" % SETUP_S
    try:
        while time.time() < deadline:
            try:
                conn, _addr = srv.accept()
            except OSError:
                continue
            deadline = time.time() + SETUP_S
            try:
                conn.settimeout(2)
                req = conn.recv(4096).decode("utf-8", "replace")
                head, _, body = req.partition("\r\n\r\n")
                # 本文が分割して届く場合に備えて読み足す
                length = 0
                for line in head.split("\r\n"):
                    if line.lower().startswith("content-length:"):
                        length = int(line.split(":", 1)[1])
                while len(body.encode()) < length:
                    chunk = conn.recv(1024)
                    if not chunk:
                        break
                    body += chunk.decode("utf-8", "replace")
                parts = head.split(" ")
                method = parts[0] if parts else "GET"
                path = parts[1] if len(parts) > 1 else "/"
                form = parse_form(body) if method == "POST" else {}
                log("setup: %s %s" % (method, path))
                if path == "/favicon.ico":
                    conn.write(b"HTTP/1.1 404 Not Found\r\n"
                               b"Content-Length: 0\r\n"
                               b"Connection: close\r\n\r\n")
                    conn.close()
                    continue
                if path == "/save":
                    for k in SETTINGS:
                        if form.get(k):
                            SETTINGS[k] = form[k].strip()
                    for k in ("i2c_sda", "i2c_scl", "bl_pin", "capture_quiet_min"):
                        try:
                            SETTINGS[k] = int(SETTINGS[k])
                        except Exception:
                            pass
                    if form.get("sensor_addr"):
                        try:
                            SETTINGS["sensor_addr"] = int(
                                form["sensor_addr"], 16)
                        except Exception:
                            pass
                    _save_json(SETTINGS_FILE, SETTINGS)
                    lights_out()
                    msg = "保存しました"
                    _http_reply(conn, setup_page(msg))
                elif path == "/newtopic":
                    # 入力中のWi-Fi設定も一緒に保存してから生成する
                    for k in ("wifi_ssid", "wifi_pass"):
                        if form.get(k):
                            SETTINGS[k] = form[k].strip()
                    import urandom
                    SETTINGS["ntfy_topic"] = "laundry-" + "".join(
                        "%02x" % urandom.getrandbits(8) for _ in range(8))
                    _save_json(SETTINGS_FILE, SETTINGS)
                    msg = "トピックを生成しました。スマホで購読してください"
                    _http_reply(conn, setup_page(msg))
                elif path == "/test":
                    ok = False
                    try:
                        connect_wifi()
                        ok = notify_ntfy("洗濯通知機のテスト通知です")
                    except Exception as e:
                        log("test notify error: %r" % e)
                    msg = "テスト通知を送りました" if ok else "テスト通知に失敗しました"
                    _http_reply(conn, setup_page(msg))
                elif path == "/delete":
                    try:
                        idx = int(form.get("index", "-1"))
                        if 0 <= idx < len(ACTIVE_PROFILES):
                            del ACTIVE_PROFILES[idx]
                            _save_json(PROFILES_FILE, ACTIVE_PROFILES)
                            msg = "プロファイルを削除しました"
                    except Exception:
                        pass
                    _http_reply(conn, setup_page(msg))
                elif path == "/sensortest":
                    try:
                        imu = make_imu()
                        ax, ay, az = imu.accel()
                        level = sample_level_s(imu, 1)
                        msg = ("センサーOK: 加速度 (%.2f, %.2f, %.2f) g、"
                               "振動レベル %.4f（静止時は約0.002）"
                               % (ax, ay, az, level))
                    except Exception as e:
                        msg = ("センサーに接続できません: %r。"
                               "ピンとアドレスを確認してください" % e)
                    _http_reply(conn, setup_page("", msg))
                elif path == "/learn":
                    try:
                        imu = make_imu()
                        imu.accel()
                    except Exception as e:
                        log("capture: sensor error %r" % e)
                        _http_reply(conn, setup_page(
                            "センサーに接続できないため、計測を"
                            "開始できませんでした: %r。"
                            "ピンとアドレスを確認してください" % e))
                        deadline = time.time() + SETUP_S
                        conn.close()
                        continue
                    _http_reply(conn, "<!DOCTYPE html><html><head>"
                                '<meta charset="utf-8">'
                                '<meta name="viewport" content="width=device-width,initial-scale=1">'
                                '<style>body{max-width:640px;margin:0 auto;padding:16px;font-family:sans-serif;line-height:1.6;font-size:17px}h1{font-size:26px}</style></head><body>'
                                "<h1>計測中です</h1><p>洗濯を開始して"
                                "ください。終わるまで記録します。"
                                + _learn_wait_text()
                                + "このページは閉じて構いません。</p>"
                                "</body></html>")
                    conn.close()
                    srv.close()
                    prof = run_capture(imu, form.get("name", "").strip())
                    try:
                        connect_wifi()
                        if prof:
                            notify_ntfy("コース「%s」を学習しました"
                                        % prof["name"])
                        else:
                            notify_ntfy("計測できませんでした（脱水を"
                                        "検出できませんでした）")
                    except Exception as e:
                        log("capture notify error: %r" % e)
                    save_state(rtc, "IDLE", 0)
                    return STANDBY_S
                elif path == "/monitor":
                    _http_reply(conn, setup_page("監視に入ります"))
                    break
                else:
                    _http_reply(conn, setup_page(msg))
            except Exception as e:
                log("setup error: %r" % e)
            try:
                conn.close()
            except Exception:
                pass
    finally:
        try:
            srv.close()
        except Exception:
            pass
        try:
            ap.active(False)
        except Exception:
            pass
    log("setup: window end")
    save_state(rtc, "IDLE", 0)
    return STANDBY_S


def sample_level_s(imu, seconds):
    n = max(1, int(seconds * 1000 // SAMPLE_MS))
    mags = []
    for _ in range(n):
        ax, ay, az = imu.accel()
        mags.append(math.sqrt(ax * ax + ay * ay + az * az))
        time.sleep_ms(SAMPLE_MS)
    mean = sum(mags) / len(mags)
    return sum(abs(m - mean) for m in mags) / len(mags)


def sample_level(imu):
    """SAMPLE_S 秒間計測し、|a| の「ばらつき」を返す。

    ばらつき = 窓の平均まわりの平均絶対偏差（MAD）。静止時は
    センサーのノイズ分（実測 ≈0.002）だけになり、振動があると
    その分だけ大きくなる。旧方式（1.0からのずれの平均）は
    チップの個体オフセット（≈0.045）に埋もれて、脱水の振動
    （ばらつき実測 ≈0.014）と静止の区別が付かなかった
    （2026-12-05 実測）。"""
    n = cfg.SAMPLE_S * 1000 // SAMPLE_MS
    mags = []
    for _ in range(n):
        ax, ay, az = imu.accel()
        mags.append(math.sqrt(ax * ax + ay * ay + az * az))
        time.sleep_ms(SAMPLE_MS)
    mean = sum(mags) / len(mags)
    return sum(abs(m - mean) for m in mags) / len(mags)


def run_once(rtc, setup_boot=False):
    """1回分の起床処理。次に寝る秒数を返す"""
    (state, num, spin, t0, spin_t0, final, last_spin,
     active_n, first_burst) = load_state(rtc)

    if state == "PENDING":
        # 通知リトライが最優先（振動は見ない）
        connect_wifi()
        if notify_ntfy(ack_token=ack_token_of(t0)):
            log("notified (retry %d)" % num)
            return enter_remind(rtc, t0)
        num += 1
        if num >= cfg.PENDING_MAX:
            log("notify gave up")
            save_state(rtc, "IDLE", 0)
            return STANDBY_S
        save_state(rtc, "PENDING", num, spin, t0)
        return cfg.RUNNING_SLEEP_S

    if state == "REMIND":
        # 終了通知への「取り出した」確認を待つ。
        # num=終了通知の時刻、t0=洗濯の開始時刻（トークンの元）
        connect_wifi()
        if fetch_ack(ack_token_of(t0)):
            log("acked: no remind")
            save_state(rtc, "IDLE", 0)
            return STANDBY_S
        if (int(time.time()) - num) >= getattr(cfg, "REMIND_MIN", 15) * 60:
            if notify_ntfy("洗濯物がまだ洗濯機に残っています"):
                log("reminded")
            save_state(rtc, "IDLE", 0)
            return STANDBY_S
        save_state(rtc, "REMIND", num, 0, t0)
        return getattr(cfg, "REMIND_POLL_S", 300)

    if setup_boot:
        # 設定ページはセンサーの状態に関係なく開く。ピン設定が
        # 違う基板でも、ここから直せるようにするため
        return run_setup_window(rtc)

    try:
        imu = make_imu()
    except Exception as e:
        log("sensor error: %r (check pin settings)" % e)
        return STANDBY_S
    level = sample_level(imu)
    active = level > cfg.VIB_ON
    log("level=%.3f active=%s state=%s num=%d spin=%d"
        % (level, active, state, num, spin))

    (state, num, spin, t0, spin_t0, final, last_spin, active_n,
     first_burst, event) = step(state, num, spin, t0, spin_t0, final,
                                last_spin, active_n, first_burst, level)
    save_state(rtc, state, num, spin, t0, spin_t0, final, last_spin,
               active_n, first_burst)
    log("state=%s quiet=%d spin=%d final=%d event=%s"
        % (state, num, spin, final, event))
    if event == "start":
        if getattr(cfg, "NOTIFY_START", False):
            # 開始検知も通知する（本番でも出す。失敗しても
            # 運転中への遷移はそのまま。終了通知が本命）
            connect_wifi()
            if notify_ntfy("洗濯を開始しました"):
                log("start notified")
    elif event == "finish":
        connect_wifi()
        if notify_ntfy(ack_token=ack_token_of(t0)):
            log("notified")
            return enter_remind(rtc, t0)
        save_state(rtc, "PENDING", 1, spin, t0)
        return cfg.RUNNING_SLEEP_S
    if state == "IDLE":
        return STANDBY_S
    return cfg.RUNNING_SLEEP_S


def main():
    lights_out()
    log("laundry v2.33 start: STAY_AWAKE=%s cause=%s"
        % (cfg.STAY_AWAKE, machine.reset_cause()))
    rtc = machine.RTC()
    # 設定ページは電源投入（PWRON）の初回だけ開く。
    # ディープスリープ起床では開かない。机上テスト
    # （STAY_AWAKE）では実行のたびに開く
    test_boot = (machine.reset_cause() == machine.PWRON_RESET
                 or cfg.STAY_AWAKE)
    while True:
        try:
            sleep_s = run_once(rtc, test_boot)
            test_boot = False
        except KeyboardInterrupt:
            # Thonny の接続・実行時は先行する自動実行に Ctrl-C が
            # 送られる。異常ではないので、跡を残さず静かに終える。
            print("interrupted: stop")
            return
        except Exception as e:
            # 本番（ディープスリープ運用）では例外で止めない。
            # 記録して寝て、次の起床でやり直す。机上テスト
            # （STAY_AWAKE）のときだけ、その場で止めて見せる。
            log("error: %r" % e)
            if cfg.STAY_AWAKE:
                raise
            sleep_s = STANDBY_S
        lights_out()
        if cfg.STAY_AWAKE:
            time.sleep(sleep_s)
        else:
            machine.deepsleep(sleep_s * 1000)


main()
