#include "targets.h"

#if defined(TARGET_RX)

#include "HwEscWeb.h"
#include "HwEscProtocol.h"
#include "config.h"
#include "devHwEsc.h"
#include <ESPAsyncWebServer.h>

// Single self-contained page; everything else is JSON.
static const char HWESC_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Hobbywing ESC</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;background:#f4f5f7;color:#222}
header{background:#1f2937;color:#fff;padding:12px 16px;font-size:18px}
main{max-width:640px;margin:0 auto;padding:12px}
.card{background:#fff;border-radius:8px;padding:12px;margin-bottom:12px;box-shadow:0 1px 2px #0002}
.row{display:flex;justify-content:space-between;align-items:center;padding:6px 0;border-bottom:1px solid #eee}
.row:last-child{border-bottom:0}
.row label{flex:1}
select,input{font-size:15px;padding:4px;min-width:130px}
button{font-size:15px;padding:8px 16px;margin-right:8px;border:0;border-radius:6px;background:#2563eb;color:#fff}
button:disabled{background:#9ca3af}
#msg{font-weight:600}
.dirty{background:#fff7d6}
small{color:#666}
</style></head><body>
<header>Hobbywing ESC</header>
<main>
<div class="card">
 <div class="row"><label>ESC output</label><select id="out"></select></div>
 <div class="row"><label>Session code <small>(8 digits)</small></label><input id="code" maxlength="8" size="9"></div>
 <div class="row"><span id="msg">Loading...</span></div>
 <div style="padding-top:8px"><button id="rd">Read ESC</button><button id="wr" disabled>Write to ESC</button></div>
 <div style="padding-top:8px"><button id="df" disabled>Load defaults</button><button id="sb" disabled>Save backup</button><button id="lb" disabled>Load backup</button></div>
 <p><small>Switch the radio off, then power the car: the ESC must not have received throttle since power-up.</small></p>
</div>
<div class="card" id="set"></div>
</main>
<script>
const R=(a,b,f)=>{let t=[];for(let v=a;v<=b;v++)t.push(f(v));return t};
const S=[
["Running mode",["Fwd/Br","Fwd/Rev/Br","Fwd/Rev"]],
["Max forward",[30,32,34,36,38,40,42,44,46,48,50,53,56,59,62,65,68,71,74,77,80,85,90,95,100].map(v=>v+"%")],
["Max reverse",["25%","50%","75%","100%"]],
["Cutoff",["Off","Auto (3.3V/cell)"].concat(R(0,34,v=>(4+v/10).toFixed(1)+" V"))],
["Thermal protection",["Off","105 C","125 C"]],
["BEC voltage",["6.0 V","7.4 V"]],
["Motor rotation",["CCW","CW"]],
["Throttle rate",R(1,30,v=>v),1],
["Neutral range",R(3,10,v=>v+"%"),0],
["Initial force",R(1,15,v=>v+"%"),0],
["Coast",R(0,15,v=>v+"%"),0],
["Drive frequency",["1K","2K","4K","8K","12K","16K","24K","32K","Custom"]],
["Softening value",R(0,30,v=>v+" deg"),0],
["Softening range",[0,10,20,25,30,35,40,45,50,55,60,65,70,75].map(v=>v+"%")],
["Drag brake",R(0,100,v=>v+"%"),0],
["Max brake",R(0,100,v=>v+"%"),0],
["Brake rate",R(1,20,v=>v),1],
["Brake frequency",["1K","2K","3K","4K","6K","8K","12K","16K","Custom"]],
["Boost timing",R(0,56,v=>v+" deg"),0],
["Boost activation",["RPM","Auto"]],
["Boost start",R(0,69,v=>(500+500*v)+" rpm"),0],
["Boost end",R(0,114,v=>(3000+500*v)+" rpm"),0],
["Turbo timing",R(0,56,v=>v+" deg"),0],
["Turbo delay",["Instant","0.02 s","0.05 s","0.1 s","0.15 s","0.2 s","0.25 s","0.3 s","0.4 s","0.5 s","0.7 s","1.0 s"]],
["Turbo increase",R(1,10,v=>(3*v)+" deg/0.1s").concat(["Instant"])],
["Turbo decrease",R(1,10,v=>(3*v)+" deg/0.1s").concat(["Instant"])]
];
// Hobbywing factory defaults (raw), same order as S
const DEF=[1,24,0,1,1,0,0,20,3,1,0,4,0,0,0,80,8,4,0,0,11,39,20,2,7,7];
// raw value of the first entry of each list (Throttle rate and Brake rate start at 1)
const RMIN=S.map(s=>s[2]||0);
const $=id=>document.getElementById(id);
let esc=null,busy=false,backup=null;
S.forEach((s,i)=>{const r=document.createElement('div');r.className='row';
 r.innerHTML='<label>'+s[0]+'</label><select id="s'+i+'">'+s[1].map((t,k)=>'<option value="'+(k+RMIN[i])+'">'+t+'</option>').join('')+'</select>';
 $('set').appendChild(r);$('s'+i).onchange=mark;});
function mark(){if(!esc)return;let d=false;S.forEach((s,i)=>{const c=+$('s'+i).value!=esc[i];$('s'+i).parentNode.classList.toggle('dirty',c);d=d||c});$('wr').textContent=d?'Write to ESC *':'Write to ESC';}
function show(j){
 $('msg').textContent=j.message||(j.valid?'':'Press Read ESC');busy=j.state==1;
 if($('out').options.length!=j.outputs+1){$('out').innerHTML='<option value="0">Off</option>'+R(1,j.outputs,v=>'<option value="'+v+'">Output '+v+'</option>').join('')}
 $('out').value=j.output; if(document.activeElement!=$('code'))$('code').value=j.code;
 backup=j.backup;
 $('rd').disabled=busy;$('wr').disabled=busy||!j.valid;$('df').disabled=busy||!j.valid;
 $('sb').disabled=busy||!j.valid;$('lb').disabled=busy||!j.valid||!backup;
 $('lb').textContent=backup?'Load backup':'Load backup (none)';
 if(j.valid&&(!esc||j.fresh)){esc=j.settings;S.forEach((s,i)=>{$('s'+i).value=esc[i]});mark()}
 if(busy)setTimeout(poll,300);
}
function poll(){fetch('/hwesc.json').then(r=>r.json()).then(show).catch(()=>{$('msg').textContent='No connection';setTimeout(poll,1000)})}
function post(u,b){return fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b}).then(r=>r.json()).then(j=>{esc=null;show(j)})}
$('rd').onclick=()=>post('/hwesc/read','code='+$('code').value);
$('wr').onclick=()=>{if(!confirm('Write these settings to the ESC?'))return;
 post('/hwesc/write','code='+$('code').value+'&settings='+S.map((s,i)=>$('s'+i).value).join(','))};
$('df').onclick=()=>{if(!confirm('Load the factory defaults? They are only sent to the ESC when you press Write.'))return;
 S.forEach((s,i)=>{$('s'+i).value=DEF[i]});mark();$('msg').textContent='Defaults loaded: press Write to save';};
$('sb').onclick=()=>{if(!confirm((backup?'Overwrite the backup':'Save a backup')+' with the settings now on the ESC?'))return;
 fetch('/hwesc/backup',{method:'POST'}).then(r=>r.json()).then(j=>{show(j)})};
$('lb').onclick=()=>{if(!backup||!confirm('Load the backup? It is only sent to the ESC when you press Write.'))return;
 S.forEach((s,i)=>{$('s'+i).value=backup[i]});mark();$('msg').textContent='Backup loaded: press Write to save';};
$('out').onchange=()=>post('/hwesc/output','out='+$('out').value);
poll();
</script></body></html>
)HTML";

static void sendJson(AsyncWebServerRequest *request, bool fresh = false)
{
    String j = "{\"state\":";
    j += (int)hwEscGetState();
    j += ",\"message\":\"";
    j += hwEscGetMessage(); // fixed strings, no quotes inside
    j += "\",\"valid\":";
    j += hwEscBlockValid() ? "true" : "false";
    j += ",\"fresh\":";
    j += (fresh || hwEscGetState() == HWESC_DONE) ? "true" : "false";
    j += ",\"dirty\":";
    j += hwEscIsDirty() ? "true" : "false";
    const int8_t out = hwEscGetOutput();
    j += ",\"output\":";
    j += out < 0 ? 0 : out + 1;
    j += ",\"outputs\":";
    j += (int)GPIO_PIN_PWM_OUTPUTS_COUNT;
    j += ",\"code\":\"";
    j += hwEscSessionCode();
    j += "\",\"settings\":[";
    for (uint8_t i = 0; i < HwEsc::S_COUNT; i++)
    {
        if (i)
            j += ',';
        j += hwEscGetRaw(i);
    }
    j += "],\"backup\":";
    uint8_t b[HwEsc::S_COUNT];
    if (hwEscGetBackup(b))
    {
        j += '[';
        for (uint8_t i = 0; i < HwEsc::S_COUNT; i++)
        {
            if (i)
                j += ',';
            j += b[i];
        }
        j += ']';
    }
    else
    {
        j += "null";
    }
    j += '}';
    request->send(200, "application/json", j);
}

static void applyCode(AsyncWebServerRequest *request)
{
    if (request->hasArg("code"))
        hwEscSetSessionCode(request->arg("code").c_str());
}

void hwEscRegisterWeb(AsyncWebServer &server)
{
    server.on("/hwesc", HTTP_GET, [](AsyncWebServerRequest *request) {
        request->send(200, "text/html", (const uint8_t *)HWESC_PAGE, strlen_P(HWESC_PAGE));
    });
    server.on("/hwesc.json", HTTP_GET, [](AsyncWebServerRequest *request) {
        sendJson(request);
    });
    server.on("/hwesc/read", HTTP_POST, [](AsyncWebServerRequest *request) {
        applyCode(request);
        hwEscStartRead();
        sendJson(request);
    });
    server.on("/hwesc/write", HTTP_POST, [](AsyncWebServerRequest *request) {
        applyCode(request);
        if (request->hasArg("settings") && hwEscBlockValid())
        {
            String v = request->arg("settings");
            int start = 0;
            for (uint8_t i = 0; i < HwEsc::S_COUNT && start <= (int)v.length(); i++)
            {
                int comma = v.indexOf(',', start);
                if (comma < 0)
                    comma = v.length();
                hwEscSetRaw(i, (uint8_t)v.substring(start, comma).toInt());
                start = comma + 1;
            }
        }
        hwEscStartWrite();
        sendJson(request);
    });
    server.on("/hwesc/backup", HTTP_POST, [](AsyncWebServerRequest *request) {
        hwEscSaveBackup();
        sendJson(request);
    });
    server.on("/hwesc/output", HTTP_POST, [](AsyncWebServerRequest *request) {
        const int out = request->hasArg("out") ? request->arg("out").toInt() : 0;
        for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
        {
            rx_config_pwm_t pwm;
            pwm.raw = config.GetPwmChannel(ch)->raw;
            const bool want = out > 0 && ch == out - 1;
            if (pwm.val.hwEsc != want)
            {
                pwm.val.hwEsc = want;
                config.SetPwmChannelRaw(ch, pwm.raw);
            }
        }
        config.Commit();
        sendJson(request);
    });
}

#endif
