#include "WebUi.h"
#include "Config.h"
#include "Settings.h"
#include "LiveData.h"
#include "Obd.h"
#include "Net.h"
#include "Gps.h"
#include <WebServer.h>

static WebServer* s_srv = nullptr;
static bool s_rebootAt = false;
static uint32_t s_rebootTime = 0;

static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OBD Gauge</title>
<style>
:root{--bg:#07090c;--panel:#12161c;--line:#2a323d;--text:#e9eef3;--dim:#8a96a3;--acc:#00c8ff;--red:#ff3b30;--amb:#ffb000;--grn:#3cdc78}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
header{padding:14px 16px;border-bottom:1px solid var(--line);display:flex;justify-content:space-between;align-items:center;position:sticky;top:0;background:var(--bg);z-index:2}
h1{font-size:18px;margin:0;letter-spacing:.5px}h1 b{color:var(--acc)}#st{color:var(--dim);font-size:13px;text-align:right}
main{max-width:860px;margin:0 auto;padding:12px}section{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:12px 14px;margin:12px 0}
h2{font-size:14px;text-transform:uppercase;letter-spacing:1px;color:var(--acc);margin:0 0 10px}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:8px}
.tile{background:#0c0f13;border:1px solid var(--line);border-radius:10px;padding:8px 10px}.tile small{color:var(--dim);display:block;font-size:12px}
.tile span{font-size:24px;font-variant-numeric:tabular-nums}.tile em{color:var(--dim);font-style:normal;font-size:12px;margin-left:4px}
.row{display:flex;gap:10px;align-items:center;padding:6px 0;border-bottom:1px solid #1a2028}.row label{flex:1;color:var(--dim)}
input,select,button{font:inherit;color:var(--text);background:#0c0f13;border:1px solid var(--line);border-radius:8px;padding:7px 9px}
input,select{width:52%}input[type=checkbox]{width:auto;transform:scale(1.3)}
button{background:var(--acc);color:#001018;border:0;font-weight:600;cursor:pointer;padding:9px 14px}button.sec{background:#1d2530;color:var(--text)}button.warn{background:var(--red);color:#fff}
.bar{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}#msg{color:var(--grn);margin-left:8px}
pre{background:#0c0f13;border:1px solid var(--line);border-radius:8px;padding:10px;min-height:60px;white-space:pre-wrap;margin:8px 0 0}
.codes span{display:inline-block;margin:4px 8px 4px 0;padding:6px 10px;border-radius:8px;background:#0c0f13;border:1px solid var(--line);font-weight:600}
.codes span.p{color:var(--amb)}.mil{color:var(--amb)}
</style></head><body>
<header><h1><b>OBD</b> Gauge</h1><div id="st">connecting...</div></header>
<main>
<section><h2>Live data</h2><div class="grid" id="live"></div></section>
<section><h2>Trouble codes</h2><div id="dtcmsg" style="color:var(--dim)">-</div><div class="codes" id="codes"></div>
<div class="bar"><button onclick="dtc('read')">Read codes</button><button class="warn" onclick="if(confirm('Clear all trouble codes? Engine off, ignition on.'))dtc('clear')">Clear codes</button></div></section>
<section><h2>Settings</h2><form id="cfg"></form>
<div class="bar"><button onclick="save()">Save</button><button class="sec" onclick="post('/api/reboot')">Reboot</button><span id="msg"></span></div></section>
<section><h2>ELM327 terminal</h2><div class="row"><input id="cmd" placeholder="e.g. ATI, ATRV, 010C" style="flex:1;width:auto"><button onclick="raw()">Send</button></div><pre id="out"></pre></section>
</main>
<script>
const $=s=>document.querySelector(s);let fields=[];
const esc=v=>String(v??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
async function j(u,o){const r=await fetch(u,o);return r.json()}
function post(u,body){return j(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded','X-Gauge':'1'},body:body||''})}
async function loadCfg(){fields=await j('/api/config');let h='',g='';
for(const f of fields){if(f.group!=g){if(g)h+='</fieldset>';g=f.group;h+=`<fieldset style="border:0;padding:0;margin:0 0 8px"><h2 style="margin-top:12px">${g}</h2>`}
let inp;if(f.options){inp=`<select name="${f.key}">`+f.options.map((o,i)=>o=='-'?'':`<option value="${i}" ${i==f.value?'selected':''}>${esc(o)}</option>`).join('')+'</select>'}
else if(f.type=='bool'){inp=`<input type="checkbox" name="${f.key}" ${f.value=='1'?'checked':''}>`}
else if(f.type=='str'&&f.secret){inp=`<input name="${f.key}" type="password" maxlength="${f.size-1}" placeholder="${f.isset?'(unchanged)':'(not set)'}" autocomplete="new-password">`+(f.min?'':`<label style="flex:0;white-space:nowrap;color:var(--dim)"><input type="checkbox" name="${f.key}__clear" style="width:auto"> clear</label>`)}
else if(f.type=='str'){inp=`<input name="${f.key}" type="text" maxlength="${f.size-1}" value="${esc(f.value)}">`}
else{inp=`<input name="${f.key}" type="number" step="${f.type=='volt'?'0.1':'1'}" min="${f.min}" max="${f.max}" value="${esc(f.value)}">`}
h+=`<div class="row"><label>${esc(f.label)}</label>${inp}</div>`}$('#cfg').innerHTML=h+'</fieldset>'}
async function save(){const fd=new FormData($('#cfg')),p=new URLSearchParams();
for(const f of fields){if(f.type=='bool')p.append(f.key,fd.get(f.key)?'1':'0');else p.append(f.key,fd.get(f.key)??'');if(fd.get(f.key+'__clear'))p.append(f.key+'__clear','1')}
const r=await post('/api/set',p.toString());$('#msg').textContent=r.ok?(r.reboot?'Saved - reboot to apply':'Saved'):'Not saved: '+r.errors.join(', ');setTimeout(()=>$('#msg').textContent='',5000);loadCfg()}
async function live(){try{const d=await j('/api/live');const s=d.status;
$('#st').innerHTML=`${esc(s.link)}: <b>${esc(s.state)}</b>${s.rate?` &middot; ${s.rate} PID/s`:''}<br>${esc(s.elm)} ${esc(s.protocol)}${s.mil?' <span class=mil>&#9679; MIL</span>':''}${s.gps?` &middot; GPS ${s.gps.fix?s.gps.sats+' sats':'no fix'}`:''}`;
$('#live').innerHTML=d.ch.map(c=>`<div class="tile"><small>${esc(c.name)}</small><span>${c.v??'--'}</span><em>${esc(c.u)}</em></div>`).join('')}catch(e){$('#st').textContent='offline'}}
function showDtc(d){$('#dtcmsg').innerHTML=(d.busy?'Working...':esc(d.message||'-'))+(d.milKnown?` &middot; MIL ${d.milOn?'<span class=mil>ON</span>':'off'}`:'');
$('#codes').innerHTML=d.codes.map(c=>`<span class="${c.k==3||c.k==16?'':'p'}">${esc(c.c)} <small>${{3:'stored',7:'pending',10:'permanent',16:'current',17:'memorized'}[c.k]||''}</small></span>`).join('')}
async function dtc(a){await post('/api/dtc?action='+a);let d;for(let i=0;i<40;i++){await new Promise(r=>setTimeout(r,500));d=await j('/api/dtc');showDtc(d);if(!d.busy)break}}
async function raw(){const c=$('#cmd').value.trim();if(!c)return;const before=(await j('/api/raw')).seq;await post('/api/raw','cmd='+encodeURIComponent(c));
for(let i=0;i<30;i++){await new Promise(r=>setTimeout(r,300));const r=await j('/api/raw');if(r.seq!=before){$('#out').textContent=r.text;break}}}
$('#cmd').addEventListener('keydown',e=>{if(e.key=='Enter')raw()});
loadCfg();live();setInterval(live,1000);j('/api/dtc').then(showDtc);
</script></body></html>)HTML";

static String jsonEscape(const String& s) {
    String o;
    o.reserve(s.length() + 4);
    for (size_t i = 0; i < s.length(); ++i) {
        char c = s[i];
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if ((uint8_t)c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o += b; }
        else o += c;
    }
    return o;
}

static const char* typeName(FieldType t) {
    switch (t) {
        case F_STR:    return "str";
        case F_BOOL:   return "bool";
        case F_VOLT10: return "volt";
        default:       return "num";
    }
}

// POSTs must carry our custom header. A form on some other web page can't
// add one, so this blocks cross-site requests from the phone's browser.
static bool authorized() {
    if (s_srv->hasHeader("X-Gauge")) return true;
    s_srv->send(403, "application/json", "{\"ok\":false,\"error\":\"missing X-Gauge header\"}");
    return false;
}

static void handleConfig() {
    String o;
    o.reserve(12 * 1024);
    o = "[";
    for (int i = 0; i < fieldCount(); ++i) {
        const Field& f = fieldAt(i);
        if (i) o += ',';
        o += "{\"key\":\"" + String(f.key) + "\",\"label\":\"" + jsonEscape(f.label) + "\",\"group\":\"" + f.group +
             "\",\"type\":\"" + typeName(f.type) + "\",\"value\":\"" + (f.secret ? String() : jsonEscape(fieldGet(f))) +
             "\",\"isset\":" + (fieldGet(f).length() ? "true" : "false") +
             ",\"min\":" + (f.type == F_VOLT10 ? String(f.min / 10.0f, 1) : String(f.min)) +
             ",\"max\":" + (f.type == F_VOLT10 ? String(f.max / 10.0f, 1) : String(f.max)) +
             ",\"size\":" + f.size + ",\"secret\":" + (f.secret ? "true" : "false");
        if (f.type == F_ENUM || f.type == F_CHANNEL) {
            o += ",\"options\":[";
            int n = f.type == F_ENUM ? enumCount(f.options) : CH_COUNT;
            for (int k = 0; k < n; ++k) {
                if (k) o += ',';
                o += '"';
                o += jsonEscape(f.type == F_ENUM ? enumName(f.options, k) : String(kChannels[k].name));
                o += '"';
            }
            o += ']';
        }
        o += '}';
    }
    o += ']';
    s_srv->send(200, "application/json", o);
}

static void handleSet() {
    if (!authorized()) return;
    uint8_t fx = 0;
    String errors;
    for (int i = 0; i < s_srv->args(); ++i) {
        const Field* f = fieldFind(s_srv->argName(i).c_str());
        if (!f) continue;
        String before = fieldGet(*f);
        String val = s_srv->arg(i);
        if (f->secret && val.length() == 0) {
            // Secrets are never sent to the page; empty means "unchanged"
            // unless the page's "clear" box was ticked.
            if (s_srv->arg(String(f->key) + "__clear") != "1") continue;
        }
        if (!fieldSet(*f, val)) {
            if (errors.length()) errors += "\",\"";
            errors += jsonEscape(f->label);
            continue;
        }
        if (fieldGet(*f) != before) fx |= f->effect;
    }
    settingsSave();
    settingsApplyEffect(fx);
    String o = String("{\"ok\":") + (errors.length() ? "false" : "true") +
               ",\"reboot\":" + (settingsRebootPending() ? "true" : "false") +
               ",\"errors\":[" + (errors.length() ? String("\"" + errors + "\"") : String()) + "]}";
    s_srv->send(200, "application/json", o);
}

static String gpsJson() {
#if HAS_GPS
    GpsStatus g = gpsStatus();
    return String(",\"gps\":{\"data\":") + (g.data ? "true" : "false") + ",\"fix\":" + (g.fix ? "true" : "false") +
           ",\"sats\":" + g.sats + ",\"hz\":" + String(g.rateHz, 1) + "}";
#else
    return String();
#endif
}

static void handleLive() {
    ObdStatus st = obdStatus();
    const DisplayUnits u = settingsUnits();
    String o = "{\"status\":{\"link\":\"" + String(st.link) + "\",\"state\":\"" + obdStateName(st.state) +
               "\",\"error\":\"" + jsonEscape(st.error) + "\",\"elm\":\"" + jsonEscape(st.elm) +
               "\",\"protocol\":\"" + jsonEscape(st.protocol) + "\",\"rate\":" + String(st.rate, 0) +
               ",\"mil\":" + (st.milKnown && st.milOn ? "true" : "false") + ",\"heap\":" + ESP.getFreeHeap() + gpsJson() + "},\"ch\":[";
    bool first = true;
    for (int i = 0; i < CH_COUNT; ++i) {
        Channel ch = (Channel)i;
        if (!obdChannelSupported(ch)) continue;
        ChannelValue v = gLive.get(ch);
        const char* unit; uint8_t dec;
        float d = toDisplay(ch, v.value, u, &unit, &dec);
        bool ok = liveFresh(v, millis(), 3000) && !isnan(d);
        if (!first) o += ',';
        first = false;
        o += "{\"name\":\"" + String(kChannels[i].name) + "\",\"u\":\"" + unit + "\",\"v\":" +
             (ok ? String(d, (unsigned)dec) : String("null")) + "}";
    }
    o += "]}";
    s_srv->send(200, "application/json", o);
}

static void handleDtcGet() {
    DtcReport r;
    obdDtcReport(r);
    String o = String("{\"busy\":") + (r.busy ? "true" : "false") + ",\"seq\":" + r.seq +
               ",\"message\":\"" + jsonEscape(r.message) + "\",\"milKnown\":" + (r.milKnown ? "true" : "false") +
               ",\"milOn\":" + (r.milOn ? "true" : "false") + ",\"codes\":[";
    for (int i = 0; i < r.count; ++i) {
        if (i) o += ',';
        o += "{\"c\":\"" + String(r.codes[i].code) + "\",\"k\":" + r.codes[i].kind + "}";
    }
    o += "]}";
    s_srv->send(200, "application/json", o);
}

static void handleDtcPost() {
    if (!authorized()) return;
    String a = s_srv->arg("action");
    if (a == "clear") obdClearDtcs(); else obdReadDtcs();
    s_srv->send(200, "application/json", "{\"ok\":true}");
}

static void handleRawGet() {
    uint32_t seq;
    String t = obdRawReply(&seq);
    s_srv->send(200, "application/json", "{\"seq\":" + String(seq) + ",\"text\":\"" + jsonEscape(t) + "\"}");
}

static void handleRawPost() {
    if (!authorized()) return;
    String c = s_srv->arg("cmd");
    c.trim();
    if (c.length() && c.length() < 40) obdRaw(c.c_str());
    s_srv->send(200, "application/json", "{\"ok\":true}");
}

void webBegin() {
    s_srv = new WebServer(WEB_PORT);
    static const char* hdrs[] = {"X-Gauge"};
    s_srv->collectHeaders(hdrs, 1);
    s_srv->on("/", HTTP_GET, [] { s_srv->send_P(200, "text/html", INDEX_HTML); });
    s_srv->on("/api/config", HTTP_GET, handleConfig);
    s_srv->on("/api/set", HTTP_POST, handleSet);
    s_srv->on("/api/live", HTTP_GET, handleLive);
    s_srv->on("/api/dtc", HTTP_GET, handleDtcGet);
    s_srv->on("/api/dtc", HTTP_POST, handleDtcPost);
    s_srv->on("/api/raw", HTTP_GET, handleRawGet);
    s_srv->on("/api/raw", HTTP_POST, handleRawPost);
    s_srv->on("/api/reboot", HTTP_POST, [] {
        if (!authorized()) return;
        s_srv->send(200, "application/json", "{\"ok\":true}");
        s_rebootAt = true;
        s_rebootTime = millis() + 500;
    });
    s_srv->onNotFound([] { s_srv->sendHeader("Location", "/"); s_srv->send(302, "text/plain", ""); });
    s_srv->begin();
}

void webLoop() {
    if (s_srv) s_srv->handleClient();
    if (s_rebootAt && (int32_t)(millis() - s_rebootTime) >= 0) {
        settingsSave();
        ESP.restart();
    }
}
