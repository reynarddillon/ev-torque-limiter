/*
  TUBES EL2150 2026 - K1-06
  ESP32: Dashboard HP untuk Pembatas Laju Torsi EV (KODE DEMO V2)

  - V2: pasangan kode Arduino TUBES_UNO_V2 (sensor arus ACS712).
    Tegangan baterai tidak diukur, jadi data volt dan bar Baterai dihapus.
    Uno dan ESP32 harus sama-sama V2 (format data berbeda dengan versi 1).
  - ESP32 hanya menampilkan data dari Arduino (tidak ada data simulasi)
  - ESP32 membuat WiFi sendiri (Access Point). HP tersambung, lalu buka 192.168.4.1
  - Arduino pin 10 -> ESP32 D16 (RX2):
      $D,mode,thr,pwm,arus,rpm,status,sesi,sumber,setir,batasRpm,jalan,kmh,ay,mu*CS
  - ESP32 D17 (TX2) -> Arduino pin 12: $G,<gas 0..100>,<setir -90..90>,<jalan 0/1>*CS
  - CS = XOR semua karakter di antara '$' dan '*' (heksadesimal, seperti NMEA 0183)
  - Gas efektif = gas x (1 - rem). Slider kembali ke 0 saat jari dilepas.
  - Kalau data Arduino tidak masuk > 1,5 detik, HP menampilkan "TIDAK ADA DATA"
  - ARUS_BATAS dan ARUS_TRIP di JavaScript harus sama dengan ARUS_BATAS_mA dan
    ARUS_TRIP_mA di kode Arduino (hanya untuk warna bar arus).

  Board   : ESP32 Dev Module (paket "esp32" by Espressif)
  Library : WiFi.h dan WebServer.h (bawaan paket ESP32)
*/
#include <WiFi.h>
#include <WebServer.h>

const char* NAMA_WIFI  = "EV-Limiter-K1-06";
const char* SANDI_WIFI = "GANTI_SANDI";   // ganti dengan sandimu sendiri, minimal 8 karakter
const int   PIN_RX2 = 16, PIN_TX2 = 17;
const long  BAUD_ARDUINO = 38400;         // harus sama dengan keEsp.begin() di Arduino

WebServer server(80);

struct DataEV {
  char mode[4] = "PML";
  int thr = 0, pwm = 0, sesi = 0, setir = 0, batas = 0, kmh = 0, mu = 80;
  float arus = 0, rpm = 0, ay = 0;
  char status[16] = "-";
  char sumber = 'P', jalan = 'K';
  unsigned long tTerima = 0, jumlahBaris = 0, rusak = 0;
} d;

int gasTerakhir = 0, setirTerakhir = 0, jalanTerakhir = 0;

// ================= Halaman web =================
const char HALAMAN[] = R"rawliteral(
<!DOCTYPE html><html lang="id"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>EV Limiter K1-06</title>
<style>
body{margin:0;padding:8px;background:#0d1117;color:#e6edf3;font-family:system-ui,sans-serif;text-align:center;
 -webkit-user-select:none;user-select:none}
h1{font-size:19px;margin:8px 0 2px}
.sub{font-size:12px;color:#8b949e}
.badges{display:flex;flex-wrap:wrap;gap:6px;justify-content:center;margin:10px 0 4px}
.badge{padding:5px 12px;border-radius:14px;font-weight:700;font-size:13px;background:#21262d}
.ket{font-size:15px;font-weight:600;min-height:20px;margin:6px 0 0}
#gauge{width:330px;max-width:96vw;display:block;margin:0 auto}
.card{background:#161b22;border-radius:12px;margin:10px auto;padding:10px 12px;max-width:420px}
.row{display:flex;align-items:center;gap:8px;margin:7px 0;font-size:14px}
.lbl{width:64px;text-align:left}
.bar{flex:1;height:14px;background:#21262d;border-radius:7px;overflow:hidden}
.fill{height:100%;width:0;transition:width .15s,background .15s}
.val{width:72px;text-align:right;font-variant-numeric:tabular-nums}
canvas{width:100%;height:140px;display:block}
#fc{width:220px;height:220px;max-width:70vw;max-height:70vw;margin:6px auto 0}
.leg{font-size:12px;color:#8b949e;margin-top:6px}
.k{display:inline-block;width:12px;height:3px;vertical-align:middle;margin:0 4px}
.ang{font-size:13px;margin-top:4px;font-variant-numeric:tabular-nums}
.jalan{display:flex;gap:8px;justify-content:center;max-width:420px;margin:10px auto 4px}
.jbtn{flex:1;padding:10px 6px;border-radius:12px;border:2px solid #30363d;background:#21262d;color:#e6edf3;
 font-weight:800;font-size:14px;font-family:inherit}
#jK.on{border-color:#3fb950;background:#1a7f37}
#jB.on{border-color:#58a6ff;background:#0d419d}
.kontrol{display:flex;align-items:center;gap:8px;justify-content:center;max-width:440px;margin:10px auto 4px}
.pedal{position:relative;width:80px;height:180px;flex:none;border-radius:16px;overflow:hidden;
 background:#21262d repeating-linear-gradient(to top,transparent 0,transparent calc(10% - 1px),#30363d calc(10% - 1px),#30363d 10%);
 touch-action:none;-webkit-touch-callout:none;-webkit-tap-highlight-color:transparent}
.pedal .isi{position:absolute;left:0;right:0;bottom:0;height:0}
#gas .isi{background:#1a7f37}
#rem .isi{background:#b62324}
.pedal .judul{position:absolute;top:8px;left:0;right:0;font-weight:800;font-size:16px}
.pedal .nilai{position:absolute;bottom:8px;left:0;right:0;font-weight:800;font-size:20px;font-variant-numeric:tabular-nums}
.pedal.mati{opacity:.3}
.setirBox{flex:1;max-width:200px}
#setir{width:100%;display:block;touch-action:none}
#hint{font-size:12px;color:#d29922;min-height:16px}
#kirim{font-size:13px;font-weight:700;color:#3fb950;margin-top:2px}
</style></head><body>
<h1>Pembatas Laju Torsi EV</h1>
<div class="sub">K1-06 &middot; EL2150 Sistem Digital dan Mikroprosesor</div>
<div class="badges">
 <span class="badge" id="mode">-</span>
 <span class="badge" id="st">-</span>
 <span class="badge" id="src">-</span>
 <span class="badge" id="jl">-</span>
 <span class="badge" id="sesi" style="display:none;background:#8957e5">SESI</span>
</div>
<div class="ket" id="ket">Menunggu data dari Arduino...</div>
<div class="sub" id="ketMode">-</div>

<svg id="gauge" viewBox="0 0 300 235">
 <circle id="bg"  cx="150" cy="150" r="118" fill="none" stroke="#30363d" stroke-width="12" transform="rotate(150 150 150)"/>
 <circle id="arc" cx="150" cy="150" r="118" fill="none" stroke="#1f6feb" stroke-width="12" transform="rotate(150 150 150)" stroke-dasharray="0 1000"/>
 <g id="ticks"></g>
 <line id="batas" stroke="#ff4d4d" stroke-width="5" stroke-linecap="round" style="display:none"/>
 <g id="needle" transform="rotate(-120 150 150)">
  <polygon points="150,46 156,150 150,170 144,150" fill="#ff7b72"/>
 </g>
 <circle cx="150" cy="150" r="11" fill="#0d1117" stroke="#ff7b72" stroke-width="3"/>
 <text id="rpm" x="150" y="207" text-anchor="middle" font-size="38" font-weight="700" fill="#ffffff">0</text>
 <text x="150" y="228" text-anchor="middle" font-size="13" fill="#c9d1d9">RPM</text>
</svg>
<div class="ang" id="kmh">&asymp; 0 km/jam (setara Wuling Air ev)</div>
<div class="leg"><span class="k" style="background:#ff4d4d;height:5px"></span>Garis merah = putaran maks aman untuk sudut setir dan kondisi jalan saat ini</div>

<div class="jalan">
 <button class="jbtn on" id="jK">JALAN KERING</button>
 <button class="jbtn" id="jB">JALAN BASAH</button>
</div>

<div class="kontrol">
 <div class="pedal mati" id="rem"><div class="isi"></div><div class="judul">REM</div><div class="nilai">0%</div></div>
 <div class="setirBox">
  <svg id="setir" viewBox="0 0 200 200">
   <g id="roda">
    <circle cx="100" cy="100" r="85" fill="none" stroke="#c9d1d9" stroke-width="16"/>
    <circle cx="100" cy="100" r="22" fill="#30363d" stroke="#c9d1d9" stroke-width="4"/>
    <rect x="20" y="94" width="58" height="12" rx="4" fill="#c9d1d9"/>
    <rect x="122" y="94" width="58" height="12" rx="4" fill="#c9d1d9"/>
    <rect x="94" y="122" width="12" height="62" rx="4" fill="#c9d1d9"/>
    <rect x="92" y="8" width="16" height="16" rx="3" fill="#ff7b72"/>
   </g>
  </svg>
  <div class="sub" id="vSetir">Setir lurus</div>
  <div id="kirim">Gas dikirim: 0%</div>
 </div>
 <div class="pedal mati" id="gas"><div class="isi"></div><div class="judul">GAS</div><div class="nilai">0%</div></div>
</div>
<div id="hint">Tahan tombol MODE 1 detik (gas di 0) untuk gas dari HP. Setir dan kondisi jalan selalu aktif.</div>

<div class="card">
 <div class="row"><span class="lbl">Gas</span><div class="bar"><div class="fill" id="bThr" style="background:#8b949e"></div></div><span class="val" id="vThr">0%</span></div>
 <div class="row"><span class="lbl">Torsi</span><div class="bar"><div class="fill" id="bPwm" style="background:#58a6ff"></div></div><span class="val" id="vPwm">0%</span></div>
 <div class="row"><span class="lbl">Arus</span><div class="bar"><div class="fill" id="bArus" style="background:#3fb950"></div></div><span class="val" id="vArus">0 mA</span></div>
</div>

<div class="card">
 <div style="font-weight:700;font-size:14px">Lingkaran gesek ban (traction control)</div>
 <canvas id="fc"></canvas>
 <div class="ang" id="vGrip">-</div>
 <div class="leg"><span class="k" style="background:#3fb950"></span>batas cengkeraman sekarang
  <span class="k" style="background:#d29922;height:4px"></span>sisa untuk akselerasi
  <span class="k" style="background:#e6edf3;width:7px;height:7px;border-radius:4px"></span>gaya menikung</div>
 <div class="leg">Garis putus-putus = batas aspal kering (&mu; 0,8)</div>
</div>

<div class="card">
 <canvas id="cv"></canvas>
 <div class="leg"><span class="k" style="background:#8b949e"></span>Gas yang diinjak
  <span class="k" style="background:#58a6ff"></span>Torsi yang diberikan
  <span class="k" style="background:#ff4d4d"></span>Cengkeraman terpakai menikung</div>
 <div class="leg">12 detik terakhir</div>
</div>
<script>
const RPM_MAKS=700, ARUS_SKALA=2000, ARUS_BATAS=1000, ARUS_TRIP=1500, N=120, G=9.81, MU_KERING=0.8;
const MODE={
 PML:{nama:'MODE PEMULA',warna:'#238636',ket:'Torsi naik bertahap 0\u2192100% dalam 1,5 detik'},
 NRM:{nama:'MODE NORMAL',warna:'#1f6feb',ket:'Torsi naik bertahap 0\u2192100% dalam 0,5 detik'}};
const ST={
 '-':['NORMAL','#238636','Torsi mengikuti gas'],
 'RAMP':['TORSI DIREDAM','#1f6feb','Gas naik cepat, torsi dinaikkan bertahap'],
 'TC':['TRACTION CONTROL','#8957e5','Cengkeraman ban terbatas, torsi dinaikkan lebih pelan'],
 'TC-POTONG':['TRACTION CONTROL','#8957e5','Terlalu cepat untuk tikungan ini, torsi dikurangi'],
 'LIMIT-ARUS':['ARUS DIBATASI','#d29922','Arus terlalu besar, torsi diturunkan'],
 'TRIP':['TRIP','#da3633','Arus berbahaya, motor diputus. Lepas gas ke 0'],
 'THROTTLE->0':['LEPAS GAS','#9e6a03','Lepas gas ke 0 untuk mengaktifkan motor']};
const R=118, C=2*Math.PI*R, L=C*240/360;
const $=id=>document.getElementById(id);
function sudut(v){return -120+240*Math.min(Math.max(v/RPM_MAKS,0),1);}
function titik(deg,r){const a=deg*Math.PI/180; return [150+r*Math.sin(a),150-r*Math.cos(a)];}

$('bg').setAttribute('stroke-dasharray',L+' '+C);
let s='';
for(let v=0;v<=RPM_MAKS;v+=50){
 const a=sudut(v), big=v%100==0, [x1,y1]=titik(a,big?92:98), [x2,y2]=titik(a,106);
 s+=`<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${big?'#e6edf3':'#8b949e'}" stroke-width="${big?3:1.5}"/>`;
 if(big){const [tx,ty]=titik(a,76); s+=`<text x="${tx}" y="${ty+5}" text-anchor="middle" font-size="14" font-weight="600" fill="#e6edf3">${v}</text>`;}
}
$('ticks').innerHTML=s;

// ---- Slider pedal (geser ke atas, kembali ke 0 saat jari dilepas) ----
let gas=0, rem=0;
function pasangPedal(id,setNilai){
 const el=$(id), isi=el.querySelector('.isi'), teks=el.querySelector('.nilai');
 let aktif=false;
 const hitung=e=>{
  const b=el.getBoundingClientRect();
  let f=(b.bottom-e.clientY)/b.height;
  f=Math.max(0,Math.min(1,f));
  return Math.round(f*20)*5;          // kelipatan 5%
 };
 const tampilkan=v=>{isi.style.height=v+'%'; teks.textContent=v+'%';};
 const ubah=v=>{setNilai(v); tampilkan(v);};
 el.addEventListener('pointerdown',e=>{e.preventDefault(); try{el.setPointerCapture(e.pointerId);}catch(_){}
  aktif=true; ubah(hitung(e)); if(navigator.vibrate) navigator.vibrate(15);});
 el.addEventListener('pointermove',e=>{ if(aktif) ubah(hitung(e)); });
 const lepas=()=>{ aktif=false; ubah(0); };
 el.addEventListener('pointerup',lepas);
 el.addEventListener('pointercancel',lepas);
 el.addEventListener('lostpointercapture',lepas);
 el.addEventListener('contextmenu',e=>e.preventDefault());
 return ubah;
}
const ubahGas=pasangPedal('gas',v=>gas=v);
const ubahRem=pasangPedal('rem',v=>rem=v);
function nilaiGas(){ return Math.round(gas*(1-rem/100)); }

// ---- Setir (putar dengan jari, kembali ke tengah saat dilepas) ----
let setir=0, setirDrag=false, sudutAwal=0, setirAwal=0;
const elS=$('setir');
function sudutJari(e){
 const b=elS.getBoundingClientRect();
 return Math.atan2(e.clientX-(b.left+b.width/2), -(e.clientY-(b.top+b.height/2)))*180/Math.PI;
}
elS.addEventListener('pointerdown',e=>{e.preventDefault(); try{elS.setPointerCapture(e.pointerId);}catch(_){}
 setirDrag=true; sudutAwal=sudutJari(e); setirAwal=setir;});
elS.addEventListener('pointermove',e=>{
 if(!setirDrag) return;
 let dl=sudutJari(e)-sudutAwal; if(dl>180) dl-=360; if(dl<-180) dl+=360;
 setir=Math.max(-90,Math.min(90,setirAwal+dl));
});
const lepasSetir=()=>{setirDrag=false;};
elS.addEventListener('pointerup',lepasSetir);
elS.addEventListener('pointercancel',lepasSetir);
elS.addEventListener('lostpointercapture',lepasSetir);
elS.addEventListener('contextmenu',e=>e.preventDefault());

// ---- Kondisi jalan ----
let jalan=0;
function pilihJalan(j){ jalan=j; $('jK').classList.toggle('on',j==0); $('jB').classList.toggle('on',j==1); }
$('jK').addEventListener('click',()=>pilihJalan(0));
$('jB').addEventListener('click',()=>pilihJalan(1));

document.addEventListener('visibilitychange',()=>{
 if(document.hidden){ ubahGas(0); ubahRem(0); setirDrag=false; setir=0; }
});

// ---- Animasi jarum speedometer + setir ----
let angNow=-120, angTarget=-120;
function animasi(){
 angNow+=(angTarget-angNow)*0.2;
 $('needle').setAttribute('transform',`rotate(${angNow} 150 150)`);
 if(!setirDrag){ setir*=0.85; if(Math.abs(setir)<0.5) setir=0; }
 $('roda').setAttribute('transform',`rotate(${setir} 100 100)`);
 const sg=Math.round(setir);
 $('vSetir').textContent= sg==0 ? 'Setir lurus' : ('Setir '+Math.abs(sg)+'\u00B0 '+(sg<0?'kiri':'kanan'));
 $('kirim').textContent='Gas dikirim: '+nilaiGas()+'%';
 requestAnimationFrame(animasi);
}
animasi();

const hist=[];
function lebar(id,f){$(id).style.width=Math.min(Math.max(f,0),1)*100+'%';}
function tanpaData(){
 $('st').textContent='TIDAK ADA DATA'; $('st').style.background='#6e7681';
 $('ket').textContent='Arduino tidak mengirim data. Pastikan kode Uno dan ESP32 sama-sama V2, lalu cek kabel pin 10 ke D16 dan GND';
 $('ket').style.color='#8b949e';
}
function tampil(d){
 if(!d.ok){ tanpaData(); return; }
 const m=MODE[d.mode]||MODE.PML;
 const st=ST[d.st]||[d.st,'#21262d',''];
 angTarget=sudut(d.rpm);
 const f=Math.min(Math.max(d.rpm/RPM_MAKS,0),1);
 $('arc').setAttribute('stroke-dasharray',(L*f)+' '+C);
 $('arc').setAttribute('stroke',st[1]=='#238636'?'#58a6ff':st[1]);
 $('rpm').textContent=Math.round(d.rpm);
 $('kmh').textContent='\u2248 '+d.kmh+' km/jam (setara Wuling Air ev)';
 const b=$('batas');
 if(d.bt>0&&d.bt<RPM_MAKS){
  const ab=sudut(d.bt), [x1,y1]=titik(ab,100), [x2,y2]=titik(ab,128);
  b.setAttribute('x1',x1); b.setAttribute('y1',y1); b.setAttribute('x2',x2); b.setAttribute('y2',y2);
  b.style.display='';
 } else b.style.display='none';
 $('mode').textContent=m.nama; $('mode').style.background=m.warna;
 $('ketMode').textContent=m.ket+' | tenaga maks tetap 100%';
 $('st').textContent=st[0]; $('st').style.background=st[1];
 $('ket').textContent=st[2]; $('ket').style.color=st[1]=='#238636'?'#3fb950':st[1];
 $('sesi').style.display=d.sesi?'':'none';
 const basah=d.jl=='B';
 $('jl').textContent=basah?'JALAN BASAH':'JALAN KERING';
 $('jl').style.background=basah?'#0d419d':'#21262d';
 const hp=d.src=='H';
 $('src').textContent=hp?'GAS: HP':'GAS: SLIDE POT';
 $('src').style.background=hp?'#8957e5':'#21262d';
 $('gas').classList.toggle('mati',!hp); $('rem').classList.toggle('mati',!hp);
 $('hint').textContent=hp?'':'Tahan tombol MODE 1 detik (gas di 0) untuk gas dari HP. Setir dan kondisi jalan selalu aktif.';
 lebar('bThr',d.thr/100); $('vThr').textContent=d.thr+'%';
 lebar('bPwm',d.pwm/100); $('vPwm').textContent=d.pwm+'%';
 lebar('bArus',d.i/ARUS_SKALA); $('vArus').textContent=Math.round(d.i)+' mA';
 $('bArus').style.background=d.i>ARUS_TRIP?'#da3633':(d.i>ARUS_BATAS?'#d29922':'#3fb950');
 const mg=Math.max(d.mu,1)/100*G, gr=Math.min(100,d.ay/mg*100);
 const sisa=Math.sqrt(Math.max(0,mg*mg-d.ay*d.ay))/(MU_KERING*G)*100;
 $('vGrip').textContent='Menikung '+(d.ay/G).toFixed(2)+' g dari maks '+(mg/G).toFixed(2)+' g ('+Math.round(gr)+'%) | sisa untuk gas '+Math.round(sisa)+'%';
 hist.push({thr:d.thr,pwm:d.pwm,gr:gr}); if(hist.length>N) hist.shift();
 grafik(); lingkaran(d);
}
function grafik(){
 const c=$('cv'), r=window.devicePixelRatio||1;
 const w=c.width=c.clientWidth*r, h=c.height=c.clientHeight*r, x=c.getContext('2d');
 const Y=p=>h-2*r-(p/100)*(h-4*r);
 x.strokeStyle='#30363d'; x.lineWidth=r;
 for(const p of [0,50,100]){x.beginPath(); x.moveTo(0,Y(p)); x.lineTo(w,Y(p)); x.stroke();}
 const garis=(k,col,tebal,putus)=>{
  x.strokeStyle=col; x.lineWidth=tebal*r; x.setLineDash(putus?[6*r,5*r]:[]); x.beginPath();
  hist.forEach((p,i)=>{const px=i*w/(N-1), py=Y(p[k]); i?x.lineTo(px,py):x.moveTo(px,py);});
  x.stroke(); x.setLineDash([]);
 };
 garis('gr','#ff4d4d',1.5,true);
 garis('thr','#8b949e',2.5,false);
 garis('pwm','#58a6ff',2.5,false);
}
function lingkaran(d){
 const c=$('fc'), r=window.devicePixelRatio||1;
 const w=c.width=c.clientWidth*r, h=c.height=c.clientHeight*r, x=c.getContext('2d');
 const cx=w/2, cy=h/2, S=(Math.min(w,h)/2-6*r)/G;      // 1 g = jari-jari kanvas
 x.strokeStyle='#30363d'; x.lineWidth=r;
 x.beginPath(); x.moveTo(0,cy); x.lineTo(w,cy); x.moveTo(cx,0); x.lineTo(cx,h); x.stroke();
 x.setLineDash([5*r,4*r]); x.strokeStyle='#8b949e';
 x.beginPath(); x.arc(cx,cy,MU_KERING*G*S,0,2*Math.PI); x.stroke(); x.setLineDash([]);
 const mg=Math.max(d.mu,1)/100*G;
 x.strokeStyle=d.jl=='B'?'#58a6ff':'#3fb950'; x.lineWidth=3*r;
 x.beginPath(); x.arc(cx,cy,mg*S,0,2*Math.PI); x.stroke();
 const ay=Math.min(d.ay,G), px=cx+(d.sr<0?-ay:ay)*S;
 const sisa=Math.sqrt(Math.max(0,mg*mg-d.ay*d.ay));
 x.strokeStyle='#d29922'; x.lineWidth=5*r; x.lineCap='round';
 x.beginPath(); x.moveTo(px,cy); x.lineTo(px,cy-sisa*S); x.stroke();
 x.fillStyle=d.ay>0.95*mg?'#ff4d4d':'#e6edf3';
 x.beginPath(); x.arc(px,cy,7*r,0,2*Math.PI); x.fill();
 x.fillStyle='#8b949e'; x.font=(11*r)+'px sans-serif';
 x.textAlign='center'; x.fillText('akselerasi',cx,12*r);
 x.textAlign='left'; x.fillText('kiri',4*r,cy-6*r);
 x.textAlign='right'; x.fillText('kanan',w-4*r,cy-6*r);
}
async function ambil(){
 try{
  const res=await fetch('/data?g='+nilaiGas()+'&s='+Math.round(setir)+'&j='+jalan,{cache:'no-store'});
  tampil(await res.json());
 } catch(e){ $('st').textContent='KONEKSI PUTUS'; $('st').style.background='#6e7681';
             $('ket').textContent='HP terputus dari WiFi ESP32'; $('ket').style.color='#8b949e'; }
 setTimeout(ambil,100);
}
ambil();
</script>
</body></html>
)rawliteral";

// ================= Terima perintah dari HP + kirim data JSON =================
void kirimData() {
  if (server.hasArg("g")) {
    int g  = server.arg("g").toInt();
    int st = server.hasArg("s") ? server.arg("s").toInt() : 0;
    int jl = server.hasArg("j") ? server.arg("j").toInt() : 0;
    if (g >= 0 && g <= 100 && st >= -90 && st <= 90 && (jl == 0 || jl == 1)) {
      char cmd[28];
      snprintf(cmd, sizeof(cmd), "$G,%d,%d,%d", g, st, jl);
      uint8_t cs = 0;
      for (char* c = cmd + 1; *c; c++) cs ^= (uint8_t)*c;
      Serial2.printf("%s*%02X\n", cmd, cs);
      gasTerakhir = g; setirTerakhir = st; jalanTerakhir = jl;
    }
  }
  char json[380];
  bool segar = (d.jumlahBaris > 0) && (millis() - d.tTerima < 1500);
  snprintf(json, sizeof(json),
    "{\"mode\":\"%s\",\"thr\":%d,\"pwm\":%d,\"i\":%.0f,\"rpm\":%.0f,\"st\":\"%s\",\"sesi\":%d,"
    "\"src\":\"%c\",\"sr\":%d,\"bt\":%d,\"jl\":\"%c\",\"kmh\":%d,\"ay\":%.1f,\"mu\":%d,\"ok\":%d}",
    d.mode, d.thr, d.pwm, d.arus, d.rpm, d.status, d.sesi,
    d.sumber, d.setir, d.batas, d.jalan, d.kmh, d.ay, d.mu, segar ? 1 : 0);
  server.send(200, "application/json", json);
}

// ================= Terima data dari Arduino =================
char baris[140];
uint8_t idx = 0;

void prosesBaris(char* s) {
  if (strncmp(s, "$D,", 3) != 0) return;     // baris selain data diabaikan
  char* bintang = strchr(s, '*');
  if (bintang == NULL) { d.rusak++; return; }
  uint8_t cs = 0;
  for (char* c = s + 1; c < bintang; c++) cs ^= (uint8_t)*c;
  if (cs != (uint8_t)strtol(bintang + 1, NULL, 16)) { d.rusak++; return; }
  *bintang = 0;

  char* f[15];
  uint8_t n = 0;
  char* p = strtok(s + 3, ",");
  while (p && n < 15) { f[n++] = p; p = strtok(NULL, ","); }
  if (n != 14) { d.rusak++; return; }        // V2: harus tepat 14 data (Uno versi lama ditolak)
  strncpy(d.mode, f[0], sizeof(d.mode) - 1);
  d.thr    = atoi(f[1]);
  d.pwm    = atoi(f[2]);
  d.arus   = atof(f[3]);
  d.rpm    = atof(f[4]);
  strncpy(d.status, f[5], sizeof(d.status) - 1);
  d.sesi   = atoi(f[6]);
  d.sumber = (f[7][0] == 'H') ? 'H' : 'P';
  d.setir  = atoi(f[8]);
  d.batas  = atoi(f[9]);
  d.jalan  = (f[10][0] == 'B') ? 'B' : 'K';
  d.kmh    = atoi(f[11]);
  d.ay     = atof(f[12]);
  d.mu     = atoi(f[13]);
  d.tTerima = millis();
  d.jumlahBaris++;
}

void bacaArduino() {
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n') { baris[idx] = 0; idx = 0; prosesBaris(baris); }
    else if (c != '\r' && idx < sizeof(baris) - 1) baris[idx++] = c;
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(BAUD_ARDUINO, SERIAL_8N1, PIN_RX2, PIN_TX2);

  WiFi.softAP(NAMA_WIFI, SANDI_WIFI);
  server.on("/", []() { server.send(200, "text/html", HALAMAN); });
  server.on("/data", kirimData);
  server.begin();

  Serial.println();
  Serial.println(F("=== Dashboard EV K1-06 (DEMO V2, sensor arus ACS712) ==="));
  Serial.print(F("WiFi   : ")); Serial.println(NAMA_WIFI);
  Serial.print(F("Sandi  : ")); Serial.println(SANDI_WIFI);
  Serial.print(F("Buka   : http://")); Serial.println(WiFi.softAPIP());
  Serial.println(F("Menunggu data dari Arduino di pin D16..."));
}

unsigned long tLapor = 0;

void loop() {
  server.handleClient();
  bacaArduino();

  // Laporan tiap 2 detik di Serial Monitor ESP32, untuk cek komunikasi dua arah
  if (millis() - tLapor >= 2000) {
    tLapor = millis();
    if (d.jumlahBaris == 0) {
      Serial.print(F("Belum ada data valid dari Arduino | baris rusak "));
      Serial.println(d.rusak);
    } else {
      Serial.print(F("Data masuk: ")); Serial.print(d.jumlahBaris);
      Serial.print(F(" | rusak ")); Serial.print(d.rusak);
      Serial.print(F(" | Thr ")); Serial.print(d.thr);
      Serial.print(F("% | PWM ")); Serial.print(d.pwm);
      Serial.print(F("% | ")); Serial.print(d.status);
      Serial.print(F(" | Jalan ")); Serial.print(d.jalan);
      Serial.print(F(" | Gas HP ")); Serial.print(gasTerakhir);
      Serial.print(F(" | Setir HP ")); Serial.print(setirTerakhir);
      Serial.print(F(" | Setir di Arduino ")); Serial.println(d.setir);
    }
  }
}