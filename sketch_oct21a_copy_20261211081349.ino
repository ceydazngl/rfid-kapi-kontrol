

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <esp_ota_ops.h>
#include <WebServer.h>
#include <SPI.h>
#include <MFRC522.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <vector>
#include <atomic>
#include <time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

// ======= KULLANICI AYARLARI =======
const char* AP_SSID = "RFID-KKS";
const char* AP_PASS = "KartPaneli26";
const char* ADMIN_USER = "admin";
const char* ADMIN_PASS = "RFID-Yonetim26";
const char* OTA_PASS = "simclever26";

// Zaman Ayarları (Türkiye UTC+3)
const char* ntpServer = "pool.ntp.org";
const long  gmtOffset_sec = 10800; 
const int   daylightOffset_sec = 0;

// ======= DONANIM PINLERİ =======
// ESP32-WROOM-32D PCB GPIO numaralari.
const int RFID_SCK_PIN = 18;
const int RFID_MISO_PIN = 19;
const int RFID_MOSI_PIN = 23;
const int SS_PIN = 5;
const int RST_PIN = 22;
const int GREEN_LED_PIN = 26;
const int RED_LED_PIN = 27;
const int LOAD_ENABLE_PIN = 25;
// GPIO25, R6 uzerinden AO3400 Gate pinini surer. HIGH: kilit beslemesi acik, LOW: kapali.
const uint8_t LOAD_ACTIVE_LEVEL = HIGH;
const uint8_t LOAD_IDLE_LEVEL = LOW;
const unsigned long UNLOCK_MS = 3000;
std::atomic<bool> unlockActive{false};

// Arduino IDE -> Wi-Fi OTA. OTA parolasi ayri OTA_PASS ayaridir.
const char* OTA_HOSTNAME = "kks";
const char* FIRMWARE_VERSION = "KKS-OTA-1.0";
const uint16_t OTA_PORT = 3232;
bool otaEnabled = false;
std::atomic<bool> otaInProgress{false};
portMUX_TYPE loadOutputMux = portMUX_INITIALIZER_UNLOCKED;
int otaLastPercent = -1;

// SCK=18, MISO=19, MOSI=23
MFRC522 mfrc522(SS_PIN, RST_PIN);

// ======= VERİ YAPILARI =======
struct AccessLog {
  String uid;
  String name;
  String time;
  bool allowed;
};

Preferences prefs;
std::vector<String> kartUID;
std::vector<String> kartIsim;
std::vector<AccessLog> historyLog;

SemaphoreHandle_t mutexUID, mutexLast, mutexLog;
char lastUID[64] = "";
char lastTime[64] = "";

WebServer server(80);

// ======= YARDIMCI FONKSİYONLAR =======
String uidToString(MFRC522::Uid &uid) {
  String s="";
  for (byte i=0; i<uid.size; i++){
    if(uid.uidByte[i] < 0x10) s += "0";
    s += String(uid.uidByte[i], HEX);
    if(i < uid.size-1) s += " ";
  }
  s.toUpperCase(); return s;
}

void getCurrentTime(char* buf, size_t len){
  struct tm timeinfo;
  if(!getLocalTime(&timeinfo, 0)){ snprintf(buf, len, "---"); return; }
  strftime(buf, len, "%d/%m/%Y %H:%M:%S", &timeinfo);
}

// ======= KILIT CIKISI VE OTA KONTROLU =======
// RFID gorevi ile OTA farkli cekirdeklerde calistigi icin GPIO25 yazmalari
// ayni kisa kritik bolumde korunur. OTA basladiktan sonra HIGH yazilamaz.
void holdLoadForOTA() {
  portENTER_CRITICAL(&loadOutputMux);
  otaInProgress.store(true);
  digitalWrite(LOAD_ENABLE_PIN, LOAD_IDLE_LEVEL);
  unlockActive.store(false);
  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, LOW);
  portEXIT_CRITICAL(&loadOutputMux);
}

void resumeAfterOTAFailure() {
  portENTER_CRITICAL(&loadOutputMux);
  digitalWrite(LOAD_ENABLE_PIN, LOAD_IDLE_LEVEL);
  unlockActive.store(false);
  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, LOW);
  otaInProgress.store(false);
  portEXIT_CRITICAL(&loadOutputMux);
}

bool configureOTA() {
  // Bos parola ile kimlik dogrulamasiz bir guncelleme servisi acilmaz.
  if (OTA_PASS == nullptr || strlen(OTA_PASS) < 8) {
    Serial.println("OTA kapali: OTA_PASS en az 8 karakter olmali.");
    return false;
  }
  if (esp_ota_get_next_update_partition(nullptr) == nullptr) {
    Serial.println("OTA kapali: OTA destekli Partition Scheme secip ilk kez UART ile yukle.");
    return false;
  }

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPort(OTA_PORT);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.setRebootOnSuccess(true);

  ArduinoOTA.onStart([]() {
    holdLoadForOTA();
    otaLastPercent = -1;
    Serial.println("OTA basladi. Kilit cikisi LOW; RFID gecisleri bekletiliyor.");
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    const int percent = total ? static_cast<int>((static_cast<uint64_t>(progress) * 100) / total) : 0;
    if (percent != otaLastPercent && (percent % 5 == 0 || percent == 100)) {
      otaLastPercent = percent;
      Serial.printf("OTA: %d%%\n", percent);
    }
  });

  ArduinoOTA.onEnd([]() {
    // Basaridan sonra ArduinoOTA yeniden baslatana kadar cikis LOW kalir.
    holdLoadForOTA();
    Serial.println("OTA tamamlandi. ESP32 yeniden baslatiliyor.");
  });

  ArduinoOTA.onError([](ota_error_t error) {
    // Baslamamis bir guncellemenin yanlis parola denemesi normal bir
    // kart gecisinin kilit darbesini kesmez.
    if (otaInProgress.load()) resumeAfterOTAFailure();
    Serial.printf("OTA hata kodu: %u\n", static_cast<unsigned int>(error));
    switch (error) {
      case OTA_AUTH_ERROR: Serial.println("OTA parolasi dogrulanamadi."); break;
      case OTA_BEGIN_ERROR: Serial.println("OTA baslatilamadi; bolum tablosunu ve bos alani kontrol et."); break;
      case OTA_CONNECT_ERROR: Serial.println("Bilgisayara OTA baglantisi kurulamadi."); break;
      case OTA_RECEIVE_ERROR: Serial.println("OTA aktarimi kesildi."); break;
      case OTA_END_ERROR: Serial.println("Yeni yazilim dogrulanamadi veya tamamlanamadi."); break;
    }
  });

  // ArduinoOTA, kks.local ve Arduino IDE ag portu ilanini kendisi baslatir.
  ArduinoOTA.begin();
  Serial.printf("OTA adi: %s | port: %u\n", OTA_HOSTNAME, static_cast<unsigned int>(OTA_PORT));
  Serial.println("OTA parola ayari: OTA_PASS. Parola seri monitore yazdirilmaz.");
  return true;
}

// ======= KART VERİTABANI =======
void loadCards(){
  if(mutexUID) xSemaphoreTake(mutexUID, portMAX_DELAY);
  kartUID.clear(); kartIsim.clear();
  String raw = prefs.getString("kartlar", "");
  int start = 0;
  while(start < raw.length()){
    int sep = raw.indexOf(';', start);
    if(sep == -1) sep = raw.length();
    String pair = raw.substring(start, sep);
    int eq = pair.indexOf('=');
    if(eq > 0){
      String u = pair.substring(0, eq); String n = pair.substring(eq + 1);
      u.trim(); n.trim();
      if(u.length()){ kartUID.push_back(u); kartIsim.push_back(n); }
    }
    start = sep + 1;
  }
  if(mutexUID) xSemaphoreGive(mutexUID);
}

void saveCards(){
  if(mutexUID) xSemaphoreTake(mutexUID, portMAX_DELAY);
  String out="";
  for(size_t i=0;i<kartUID.size();i++){
    if(i) out += ";"; out += kartUID[i] + "=" + kartIsim[i];
  }
  if(mutexUID) xSemaphoreGive(mutexUID);
  prefs.putString("kartlar", out);
}

// Mutexsiz iç fonksiyonlar (Sadece task veya handler içinde çağrılmalı)
String getNameInternal(const String &uid){
  for(size_t i=0;i<kartUID.size();i++) if(kartUID[i].equalsIgnoreCase(uid)) return kartIsim[i];
  return "(Tanımsız)";
}
bool isAllowedInternal(const String &uid){
  for(size_t i=0;i<kartUID.size();i++) if(kartUID[i].equalsIgnoreCase(uid)) return true;
  return false;
}

bool addCard(const String &uid, const String &name){
  bool exists=false;
  if(mutexUID) xSemaphoreTake(mutexUID, portMAX_DELAY);
  if(isAllowedInternal(uid)) exists=true;
  if(!exists){ kartUID.push_back(uid); kartIsim.push_back(name); }
  if(mutexUID) xSemaphoreGive(mutexUID);
  if(!exists){ saveCards(); return true; }
  return false;
}

bool removeCard(const String &uid){
  bool rem=false;
  if(mutexUID) xSemaphoreTake(mutexUID, portMAX_DELAY);
  for(size_t i=0;i<kartUID.size();i++) if(kartUID[i].equalsIgnoreCase(uid)){
    kartUID.erase(kartUID.begin()+i); kartIsim.erase(kartIsim.begin()+i);
    rem=true; break;
  }
  if(mutexUID) xSemaphoreGive(mutexUID);
  if(rem) saveCards(); return rem;
}

// ==========================================
// 1. DASHBOARD SAYFASI (Takip)
// ==========================================
const char PAGE_DASHBOARD[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="tr">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>KKS · Kartlı Geçiş</title>
<style>
:root{color-scheme:dark;--bg:#101820;--panel:#192630;--edge:#30434f;--muted:#b6c7ce;--mint:#89e2c1;--red:#ffaaa4}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:#f2f7f7;font:16px system-ui,sans-serif}header{border-bottom:1px solid var(--edge);background:#15212a}nav,main{max-width:980px;margin:auto;padding:18px 20px}nav{display:flex;align-items:center;gap:16px;flex-wrap:wrap}nav strong{margin-right:auto}a{color:var(--muted);text-decoration:none}a[aria-current]{color:var(--mint)}main{padding-top:30px}h1{font-size:clamp(28px,6vw,42px);margin:0 0 16px}h2{margin:0 0 12px;font-size:19px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,270px),1fr));gap:14px}.card{background:var(--panel);border:1px solid var(--edge);border-radius:16px;padding:19px;margin-bottom:14px}.muted,small{color:var(--muted)}.ok{color:var(--mint)}.bad{color:var(--red)}.uid{font-family:monospace;overflow-wrap:anywhere}p{margin:8px 0}.scroll{overflow:auto}table{width:100%;border-collapse:collapse;text-align:left}th,td{padding:10px;border-bottom:1px solid var(--edge);overflow-wrap:anywhere}label{display:block;margin:12px 0 5px}input,button{font:inherit;border-radius:8px;padding:9px 12px}input{width:100%;background:#101820;color:inherit;border:1px solid var(--edge)}button{cursor:pointer;border:1px solid transparent;background:var(--mint);color:#10251f;font-weight:600}button:disabled{opacity:.55;cursor:default}button.secondary{background:transparent;border-color:var(--edge);color:var(--red)}form button{margin-top:12px}#connection{min-height:1.5em}
</style>
<header><nav><strong>KKS · Kartlı Geçiş</strong><a id="monitorLink" href="/">Canlı takip</a><a id="adminLink" href="/admin">Kart yönetimi</a></nav></header>
<main>
<section id="monitor" hidden>
<h1>Geçiş takibi</h1>
<div class="grid">
<section class="card"><h2>Son okutulan kart</h2><p id="decision">Kart bekleniyor</p><p id="lastName"></p><p id="lastUid" class="uid muted"></p><small id="lastTime"></small></section>
<section class="card"><h2>Kapı kilidi çıkışı</h2><p id="lockState">Durum bekleniyor</p><small>Kapı konumu sensörle ölçülmüyor.</small></section>
</div>
<section class="card"><h2>Son 50 geçiş</h2><div class="scroll"><table><thead><tr><th>Zaman</th><th>İsim</th><th>UID</th><th>Karar</th></tr></thead><tbody id="history"></tbody></table></div></section>
</section>
<section id="management" hidden>
<h1>Kart yönetimi</h1>
<section class="card"><h2>Yeni kart kaydet</h2><p class="muted">Kartı okut ve UID'yi forma al.</p>
<form id="addForm"><label for="uid">Kart UID</label><input id="uid" required readonly><button id="copyUid" type="button" disabled>Son okutulan kartı al</button><label for="name">Kişi adı</label><input id="name" required maxlength="60" autocomplete="off"><button id="save" type="submit">Kartı kaydet</button></form><p id="message" role="status"></p></section>
<section class="card"><h2>Kayıtlı kartlar</h2><label for="filter">İsim veya UID ile ara</label><input id="filter" type="search"><div class="scroll"><table><thead><tr><th>İsim</th><th>UID</th><th>İşlem</th></tr></thead><tbody id="cards"></tbody></table></div></section>
</section>
<p id="connection" class="muted" role="status"></p>
</main>
<script>
const el = id => document.getElementById(id);
const admin = location.pathname === '/admin';
el(admin ? 'management' : 'monitor').hidden = false;
el(admin ? 'adminLink' : 'monitorLink').setAttribute('aria-current', 'page');
let latestUid = '';
let cards = [];
let busy = false;

async function request(path, data) {
  const options = data ? {method: 'POST', body: new URLSearchParams(data)} : {cache: 'no-store'};
  const response = await fetch(path, options);
  if (!response.ok) throw new Error(await response.text());
  return response;
}

function row(body, values) {
  const tr = body.insertRow();
  values.forEach(value => { tr.insertCell().textContent = value; });
  return tr;
}

function showCards() {
  const query = el('filter').value.trim().toLocaleLowerCase('tr');
  const body = el('cards');
  body.replaceChildren();
  const filtered = cards.filter(card => (card.name + ' ' + card.uid).toLocaleLowerCase('tr').includes(query));
  if (!filtered.length) row(body, [query ? 'Eşleşen kart yok' : 'Kayıtlı kart yok', '', '']);
  filtered.forEach(card => {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'secondary';
    button.textContent = 'Sil';
    button.onclick = () => {
      if (confirm(card.name + ' için kart kaydı silinsin mi?')) {
        change('/remove', {uid: card.uid});
      }
    };
    row(body, [card.name, card.uid]).insertCell().append(button);
  });
}

async function loadCards() {
  cards = await (await request('/list')).json();
  showCards();
}

async function change(path, data) {
  if (busy) return;
  busy = true;
  el('save').disabled = true;
  try {
    el('message').textContent = await (await request(path, data)).text();
    if (path === '/add') el('addForm').reset();
    await loadCards();
  } catch (error) {
    el('message').textContent = error.message;
  } finally {
    busy = false;
    el('save').disabled = false;
  }
}

async function refresh() {
  try {
    const last = await (await request('/last')).json();
    if (admin) {
      latestUid = last.uid;
      el('copyUid').disabled = !latestUid;
    } else {
      el('lockState').textContent = last.unlockActive ? 'Kilide enerji veriliyor' : 'Kilit çıkışı kapalı';
      el('lockState').className = last.unlockActive ? 'ok' : '';
      const history = await (await request('/history')).json();
      const recent = history[0];
      if (recent) {
        el('decision').textContent = recent.allowed ? 'Geçiş izni verildi' : 'Geçiş reddedildi';
        el('decision').className = recent.allowed ? 'ok' : 'bad';
        el('lastName').textContent = recent.name;
        el('lastUid').textContent = recent.uid;
        el('lastTime').textContent = recent.time;
      }
      const body = el('history');
      body.replaceChildren();
      if (!history.length) row(body, ['Henüz geçiş yok', '', '', '']);
      history.forEach(item => {
        const tr = row(body, [item.time, item.name, item.uid, item.allowed ? 'İzin verildi' : 'Reddedildi']);
        tr.lastElementChild.className = item.allowed ? 'ok' : 'bad';
      });
    }
    el('connection').textContent = '';
  } catch {
    el('connection').textContent = 'ESP32 ile bağlantı kurulamadı. RFID Wi-Fi ağına bağlı olduğunu kontrol et.';
  } finally {
    setTimeout(refresh, 1000);
  }
}

el('copyUid').onclick = () => { el('uid').value = latestUid; el('name').focus(); };
el('filter').oninput = showCards;
el('addForm').onsubmit = event => {
  event.preventDefault();
  change('/add', {uid: el('uid').value, isim: el('name').value.trim()});
};
if (admin) loadCards().catch(error => { el('message').textContent = error.message; });
refresh();
</script>
</html>
)rawliteral";

// ======= REQUEST HANDLERS =======
bool checkAuth(){ if(!server.authenticate(ADMIN_USER, ADMIN_PASS)){ server.requestAuthentication(); return false;} return true; }

void handleDashboard(){ if(!checkAuth()) return; server.send_P(200,"text/html", PAGE_DASHBOARD); }
void handleAdmin(){ if(!checkAuth()) return; server.send_P(200,"text/html", PAGE_DASHBOARD); }

String jsonText(const String &value) {
  String escaped;
  for (size_t i = 0; i < value.length(); i++) {
    const unsigned char c = value[i];
    if (c == '"' || c == '\\') escaped += '\\';
    if (c < 32) {
      char code[7];
      snprintf(code, sizeof(code), "\\u%04x", static_cast<unsigned int>(c));
      escaped += code;
    } else {
      escaped += static_cast<char>(c);
    }
  }
  return escaped;
}

void handleLast(){ if(!checkAuth()) return;
  String L="", T="";
  if(mutexLast) xSemaphoreTake(mutexLast, portMAX_DELAY);
  L = String(lastUID); T = String(lastTime);
  if(mutexLast) xSemaphoreGive(mutexLast);
  
  String nm = "(Tanımsız)"; bool ok = false;
  if(mutexUID) xSemaphoreTake(mutexUID, portMAX_DELAY);
  nm = getNameInternal(L); ok = isAllowedInternal(L);
  if(mutexUID) xSemaphoreGive(mutexUID);

  String js = "{\"uid\":\""+jsonText(L)+"\",\"name\":\""+jsonText(nm)+"\",\"time\":\""+jsonText(T)+"\",\"allowed\":"+(ok?"true":"false")+",\"unlockActive\":"+(unlockActive.load()?"true":"false")+"}";
  server.send(200,"application/json",js);
}

void handleHistory(){ if(!checkAuth()) return;
  String out="[";
  if(mutexLog) xSemaphoreTake(mutexLog, portMAX_DELAY);
  for(size_t i=0; i<historyLog.size(); i++){
    if(i) out+=",";
    out += "{\"uid\":\""+jsonText(historyLog[i].uid)+"\",\"name\":\""+jsonText(historyLog[i].name)+"\",\"time\":\""+jsonText(historyLog[i].time)+"\",\"allowed\":"+(historyLog[i].allowed?"true":"false")+"}";
  }
  if(mutexLog) xSemaphoreGive(mutexLog);
  out += "]";
  server.send(200,"application/json",out);
}

void handleList(){ if(!checkAuth()) return;
  String out="[";
  if(mutexUID) xSemaphoreTake(mutexUID, portMAX_DELAY);
  for(size_t i=0;i<kartUID.size();i++){
    if(i) out+=","; out += "{\"uid\":\""+jsonText(kartUID[i])+"\",\"name\":\""+jsonText(kartIsim[i])+"\"}";
  }
  if(mutexUID) xSemaphoreGive(mutexUID);
  out += "]";
  server.send(200,"application/json",out);
}

void handleAdd(){ if(!checkAuth()) return;
  String uid=server.arg("uid"); String isim=server.arg("isim");
  uid.trim();
  isim.trim();
  if (uid.isEmpty() || isim.isEmpty() || isim.length() > 180 || isim.indexOf(';') >= 0) {
    server.send(400, "text/plain; charset=utf-8", "Geçerli bir UID ve noktalı virgül içermeyen bir isim gir.");
    return;
  }
  for (size_t i = 0; i < uid.length(); i++) {
    if (!isxdigit(static_cast<unsigned char>(uid[i])) && uid[i] != ' ') {
      server.send(400, "text/plain; charset=utf-8", "Kart UID biçimi geçersiz.");
      return;
    }
  }
  if(addCard(uid,isim)) server.send(200,"text/plain; charset=utf-8","Kayıt Başarılı"); else server.send(409,"text/plain; charset=utf-8","Kart zaten kayıtlı.");
}
void handleRemove(){ if(!checkAuth()) return;
  String uid=server.arg("uid");
  if(removeCard(uid)) server.send(200,"text/plain; charset=utf-8","Silindi"); else server.send(404,"text/plain; charset=utf-8","Kart bulunamadı.");
}

// ======= RFID GÖREVİ (TASK) =======
void TaskRFID(void *pv){ 
  Serial.println("RFID Modulu Dinlemede...");
  unsigned long unlockStarted = 0;
  unsigned long ledStarted = 0;
  int activeLed = -1;

  while(1){
    if (otaInProgress.load()) {
      activeLed = -1;
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }
    const unsigned long now = millis();
    if (unlockActive.load() && now - unlockStarted >= UNLOCK_MS) {
      portENTER_CRITICAL(&loadOutputMux);
      digitalWrite(LOAD_ENABLE_PIN, LOAD_IDLE_LEVEL);
      unlockActive.store(false);
      portEXIT_CRITICAL(&loadOutputMux);
    }
    if (activeLed >= 0) {
      if (now - ledStarted < 1000) {
        vTaskDelay(pdMS_TO_TICKS(20));
        continue;
      }
      digitalWrite(activeLed, LOW);
      activeLed = -1;
    }
    // 1. Kart var mı?
    if(!mfrc522.PICC_IsNewCardPresent()) { vTaskDelay(50/portTICK_PERIOD_MS); continue; }
    if(!mfrc522.PICC_ReadCardSerial()) { vTaskDelay(50/portTICK_PERIOD_MS); continue; }

    // 2. UID Oku
    String uid = uidToString(mfrc522.uid);
    Serial.print("KART OKUNDU: "); Serial.println(uid); // Debug için

    // 3. Zamanı Al
    char nowTime[30]; getCurrentTime(nowTime, sizeof(nowTime));

    // 4. "Son Okunan" olarak kaydet
    if(mutexLast) xSemaphoreTake(mutexLast, portMAX_DELAY);
    snprintf(lastUID, sizeof(lastUID), "%s", uid.c_str());
    snprintf(lastTime, sizeof(lastTime), "%s", nowTime);
    if(mutexLast) xSemaphoreGive(mutexLast);

    // 5. Veritabanından İsim Kontrolü
    if(mutexUID) xSemaphoreTake(mutexUID, portMAX_DELAY);
    String logName = getNameInternal(uid);
    bool logAllow = isAllowedInternal(uid);
    if(mutexUID) xSemaphoreGive(mutexUID);
    // OTA baslangici ile eszamanli bir kart okumasi HIGH yazamaz.
    bool cardProcessed = false;
    portENTER_CRITICAL(&loadOutputMux);
    if (!otaInProgress.load()) {
      activeLed = logAllow ? GREEN_LED_PIN : RED_LED_PIN;
      ledStarted = millis();
      digitalWrite(activeLed, HIGH);
      if (logAllow && !unlockActive.load()) {
        unlockStarted = millis();
        digitalWrite(LOAD_ENABLE_PIN, LOAD_ACTIVE_LEVEL);
        unlockActive.store(true);
      }
      cardProcessed = true;
    }
    portEXIT_CRITICAL(&loadOutputMux);
    if (!cardProcessed) {
      mfrc522.PICC_HaltA();
      mfrc522.PCD_StopCrypto1();
      continue;
    }

    // 6. Geçmişe Ekle
    if(mutexLog) xSemaphoreTake(mutexLog, portMAX_DELAY);
    AccessLog newLog = {uid, logName, String(nowTime), logAllow};
    historyLog.insert(historyLog.begin(), newLog); // En başa ekle
    if(historyLog.size() > 50) historyLog.pop_back(); // 50'yi geçerse sondan sil
    if(mutexLog) xSemaphoreGive(mutexLog);

    // 7. Durdur
    mfrc522.PICC_HaltA(); 
    mfrc522.PCD_StopCrypto1();
    
    // Peş peşe aynı okumayı engellemek için kısa bekleme
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ======= WEB SERVER GÖREVİ (YENİ EKLENDİ) =======
void TaskServer(void *pv){
  Serial.println("Web Sunucusu Task Baslatildi...");
  while(1){
    if (otaEnabled) ArduinoOTA.handle();
    server.handleClient();
    // Watchdog Timer'ın devreye girmemesi için minik bir gecikme
    vTaskDelay(5 / portTICK_PERIOD_MS);
  }
}

// ======= SETUP =======
void setup(){
  digitalWrite(LOAD_ENABLE_PIN, LOAD_IDLE_LEVEL);
  pinMode(LOAD_ENABLE_PIN, OUTPUT);
  Serial.begin(115200);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, LOW);
  
  // 1. ÖNCE SPI ve RFID Başlat (Donanım önceliği)
  SPI.begin(RFID_SCK_PIN, RFID_MISO_PIN, RFID_MOSI_PIN, SS_PIN);
  mfrc522.PCD_Init();
  delay(100);
  mfrc522.PCD_SetAntennaGain(mfrc522.RxGain_max); // Anten gücü maksimum
  
  Serial.println("--------------------------------");
  Serial.print("RC522 Versiyon: ");
  mfrc522.PCD_DumpVersionToSerial(); 
  Serial.println("--------------------------------");

  // 2. Değişkenler ve Ayarlar
  if (!prefs.begin("rfid", false)) {
    Serial.println("Kart veritabani acilamadi. AO3400 yuk cikisi kapali.");
    return;
  }
  mutexUID=xSemaphoreCreateMutex();
  mutexLast=xSemaphoreCreateMutex();
  mutexLog=xSemaphoreCreateMutex();
  loadCards();

  // Wi-Fi baslatilamasa da kayitli kartlar yerel olarak calisir.
  if (xTaskCreatePinnedToCore(TaskRFID, "RFID", 8192, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("RFID gorevi baslatilamadi. AO3400 yuk cikisi kapali.");
    return;
  }

  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASS)) {
    Serial.println("RFID-KKS agi baslatilamadi.");
    return;
  }
  Serial.print("Panel adresi: http://");
  Serial.println(WiFi.softAPIP());

  // 5. Sunucu Rotaları
  server.on("/", handleDashboard);
  server.on("/admin", handleAdmin);
  server.on("/last", handleLast);
  server.on("/history", handleHistory);
  server.on("/list", handleList);
  server.on("/add", HTTP_POST, handleAdd);
  server.on("/remove", HTTP_POST, handleRemove);

  Serial.print("Yazilim surumu: ");
  Serial.println(FIRMWARE_VERSION);
  otaEnabled = configureOTA();
  // OTA hazir degilse mevcut web panelinin mDNS adi yine kullanilabilir.
  if (!otaEnabled) MDNS.begin(OTA_HOSTNAME);
  Serial.println("Panel: http://kks.local veya seri monitordeki IP adresi");
  server.begin();

  // 7. WEB SERVER Görevini Başlat (Core 1'e sabitlendi - YENİ EKLENDİ)
  xTaskCreatePinnedToCore(TaskServer,"Server",8192,NULL,1,NULL,1);
}

void loop(){ 
  // Ana loop artık boş.
  // İşlemler TaskRFID ve TaskServer içerisinde dönüyor.
  // loop() fonksiyonunu silmemelisin, Arduino yapısı gereği boş da olsa kalmalı.
}