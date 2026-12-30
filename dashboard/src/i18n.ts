export type Lang = 'en' | 'si' | 'ta'
const T: Record<string, [string, string, string]> = {
  fleet: ['Fleet', 'රොබෝ කණ්ඩායම', 'ரோபோ குழு'], twin: ['Live twin', 'සජීවී නිවුන්', 'நேரடி இரட்டை'], motions: ['Motions', 'චලන', 'அசைவுகள்'], alerts: ['Alerts', 'අනතුරු ඇඟවීම්', 'எச்சரிக்கைகள்'],
  maintenance: ['Maintenance', 'නඩත්තුව', 'பராமரிப்பு'], settings: ['Settings', 'සැකසුම්', 'அமைப்புகள்'], detail: ['Robot detail', 'රොබෝ විස්තර', 'ரோபோ விவரம்'],
  signin: ['Sign in', 'පිවිසෙන්න', 'உள்நுழைக'], signout: ['Sign out', 'ඉවත් වන්න', 'வெளியேறு'], email: ['Email', 'විද්‍යුත් තැපෑල', 'மின்னஞ்சல்'], password: ['Password', 'මුරපදය', 'கடவுச்சொல்'],
  online: ['Online', 'සබැඳි', 'இணைப்பில்'], offline: ['Offline', 'නොසබැඳි', 'இணைப்பு இல்லை'], battery: ['Battery', 'බැටරිය', 'மின்கலம்'], state: ['State', 'තත්ත්වය', 'நிலை'], speed: ['Speed', 'වේගය', 'வேகம்'], power: ['Power', 'බලය', 'மின்திறன்'],
  hottest: ['Hottest joint', 'උණුසුම්ම සන්ධිය', 'வெப்பமான மூட்டு'], tilt: ['Tilt', 'ඇලවීම', 'சாய்வு'], delay: ['Delay', 'ප්‍රමාදය', 'தாமதம்'], weight: ['Foot load', 'පාද බර', 'பாத சுமை'],
  stand: ['Stand', 'නැගිටින්න', 'எழுந்திரு'], rest: ['Rest', 'විවේකය', 'ஓய்வு'], stop: ['Stop', 'නවතින්න', 'நிறுத்து'], estop: ['Emergency stop', 'හදිසි නැවතුම', 'அவசர நிறுத்தம்'], clear: ['Clear fault', 'දෝෂය ඉවත් කරන්න', 'பிழையை நீக்கு'],
  drive: ['Drive', 'පදවන්න', 'இயக்கு'], drivehint: ['Hold a direction. The robot stops when you let go.', 'දිශාවක් තද කරගෙන සිටින්න. අත හැරිය විට රොබෝ නවතී.', 'ஒரு திசையை அழுத்திப் பிடிக்கவும். விட்டால் ரோபோ நிற்கும்.'],
  play: ['Play', 'ධාවනය', 'இயக்கு'], ack: ['Acknowledge', 'දැනුවත් වූ බව', 'ஒப்புக்கொள்'], acked: ['Acknowledged by', 'දැනුවත් වූයේ', 'ஒப்புக்கொண்டவர்'], none_alert: ['Nothing needs attention.', 'අවධානය අවශ්‍ය කිසිවක් නැත.', 'கவனம் தேவைப்படுவது எதுவும் இல்லை.'],
  add: ['Add robot', 'රොබෝවක් එක් කරන්න', 'ரோபோவைச் சேர்'], name: ['Name', 'නම', 'பெயர்'], site: ['Place', 'ස්ථානය', 'இடம்'], size: ['Size', 'ප්‍රමාණය', 'அளவு'], empty: ['No robots yet. Add the first one to get its setup file.', 'තවම රොබෝවරු නැත. පළමු රොබෝව එක් කරන්න.', 'இன்னும் ரோபோக்கள் இல்லை. முதல் ரோபோவைச் சேர்க்கவும்.'],
  setupfile: ['Setup file', 'සැකසුම් ගොනුව', 'அமைவு கோப்பு'], setuphint: ['Shown once. Download it now and send it to the robot during Bluetooth setup.', 'එක් වරක් පමණක් පෙන්වයි. දැන් බාගන්න.', 'ஒருமுறை மட்டுமே காட்டப்படும். இப்போது பதிவிறக்கவும்.'], download: ['Download', 'බාගන්න', 'பதிவிறக்கு'], close: ['Close', 'වසන්න', 'மூடு'],
  open: ['Open', 'විවෘත', 'திறந்த'], closed: ['Closed', 'වසා ඇත', 'மூடப்பட்டது'], language: ['Language', 'භාෂාව', 'மொழி'], people: ['People', 'පුද්ගලයින්', 'நபர்கள்'], firmware: ['Firmware', 'ස්ථිරාංග', 'நிலைபொருள்'], upload: ['Upload', 'උඩුගත කරන්න', 'பதிவேற்று'], install: ['Install', 'ස්ථාපනය', 'நிறுவு'],
  version: ['Version', 'අනුවාදය', 'பதிப்பு'], role: ['Role', 'භූමිකාව', 'பங்கு'], create: ['Create', 'සාදන්න', 'உருவாக்கு'], lasthour: ['Last hour', 'පසුගිය පැය', 'கடந்த மணிநேரம்'], load: ['Peak joint load', 'උපරිම සන්ධි බර', 'உச்ச மூட்டு சுமை'], temp: ['Hottest joint', 'උණුසුම්ම සන්ධිය', 'வெப்பமான மூட்டு'],
  learning: ['Learning the normal load of this joint', 'සාමාන්‍ය බර ඉගෙන ගනිමින්', 'இயல்பான சுமையைக் கற்கிறது'], ok: ['Healthy', 'හොඳයි', 'நலம்'], wear: ['Wearing', 'ගෙවී යමින්', 'தேய்மானம்'], replace: ['Replace', 'මාරු කරන්න', 'மாற்றவும்'], nodata: ['Joint health appears after the robot has walked for a while.', 'රොබෝව මද වේලාවක් ඇවිද ගිය පසු සන්ධි සෞඛ්‍යය පෙන්වයි.', 'ரோபோ சிறிது நேரம் நடந்த பிறகு மூட்டு நலம் தோன்றும்.'],
  events: ['Events', 'සිදුවීම්', 'நிகழ்வுகள்'], live: ['Live', 'සජීවී', 'நேரடி'], waiting: ['Waiting for the robot', 'රොබෝව එනතුරු', 'ரோபோவுக்காகக் காத்திருக்கிறது'], walkspeed: ['Walking speed', 'ඇවිදීමේ වේගය', 'நடை வேகம்'], charts_empty: ['No history in this period.', 'මෙම කාලය තුළ දත්ත නැත.', 'இந்தக் காலத்தில் தரவு இல்லை.'],
  't.boot': ['Starting', 'ආරම්භ වෙමින්', 'தொடங்குகிறது'], 't.calibrating': ['Calibrating', 'ක්‍රමාංකනය', 'அளவீடு'], 't.ready': ['Resting', 'විවේකයෙන්', 'ஓய்வில்'], 't.rising': ['Standing up', 'නැගිටිමින්', 'எழுகிறது'], 't.stand': ['Standing', 'සිටගෙන', 'நிற்கிறது'], 't.walk': ['Walking', 'ඇවිදිමින්', 'நடக்கிறது'], 't.gesture': ['Performing', 'චලනයක් කරමින්', 'அசைவு செய்கிறது'],
  't.lowering': ['Sitting down', 'පහත් වෙමින්', 'அமர்கிறது'], 't.falling': ['Falling', 'වැටෙමින්', 'விழுகிறது'], 't.fallen': ['Fallen', 'වැටී ඇත', 'விழுந்தது'], 't.fault': ['Fault', 'දෝෂයක්', 'பிழை'], 't.estop': ['Emergency stop', 'හදිසි නැවතුම', 'அவசர நிறுத்தம்'],
  'a.offline': ['Connection lost', 'සම්බන්ධතාව බිඳුණි', 'இணைப்பு துண்டிப்பு'], 'a.fall': ['The robot fell', 'රොබෝව වැටුණි', 'ரோபோ விழுந்தது'], 'a.battery_low': ['Battery low', 'බැටරිය අඩුයි', 'மின்கலம் குறைவு'], 'a.battery_empty': ['Battery empty', 'බැටරිය හිස්', 'மின்கலம் காலி'], 'a.overcurrent': ['Joint blocked or overloaded', 'සන්ධියක් හිරවී ඇත', 'மூட்டு அதிக சுமை'], 'a.overtemperature': ['Joint too hot', 'සන්ධිය අධික ලෙස රත්', 'மூட்டு அதிக வெப்பம்'],
  'a.temperature_warning': ['Joint getting hot', 'සන්ධිය රත් වෙමින්', 'மூட்டு சூடாகிறது'], 'a.imu': ['Balance sensor fault', 'සමතුලිත සංවේදක දෝෂය', 'சமநிலை உணரி பிழை'], 'a.joint_lost': ['A joint stopped answering', 'සන්ධියක් ප්‍රතිචාර නොදක්වයි', 'மூட்டு பதிலளிக்கவில்லை'], 'a.estop': ['Emergency stop pressed', 'හදිසි නැවතුම ඔබා ඇත', 'அவசர நிறுத்தம் அழுத்தப்பட்டது'], 'a.command_timeout': ['Stopped: remote control went silent', 'දුරස්ථ පාලනය නිහඬ විය', 'தொலை கட்டுப்பாடு நின்றது'], 'a.wear': ['Joint wear', 'සන්ධි ගෙවීම', 'மூட்டு தேய்மானம்'],
}
let lang: Lang = 'en'
try { const l = localStorage.getItem('xivix-lang'); if (l === 'si' || l === 'ta') lang = l } catch { /* storage may be blocked */ }
export const getLang = () => lang
export const setLang = (l: Lang) => { lang = l; document.documentElement.lang = l; try { localStorage.setItem('xivix-lang', l) } catch { /* fine */ } }
document.documentElement.lang = lang
export const t = (k: string) => { const r = T[k]; return r ? r[lang === 'si' ? 1 : lang === 'ta' ? 2 : 0] : k }
const SIDE = { l: ['Left', 'වම්', 'இடது'], r: ['Right', 'දකුණු', 'வலது'] }
const PART: Record<string, string[]> = { hip_yaw: ['hip turn', 'උකුල හැරීම', 'இடுப்பு திருப்பம்'], hip_roll: ['hip side', 'උකුල පැත්ත', 'இடுப்பு பக்கம்'], hip_pitch: ['hip swing', 'උකුල පැද්දීම', 'இடுப்பு ஊசல்'], knee: ['knee', 'දණහිස', 'முழங்கால்'], ankle_pitch: ['ankle swing', 'වළලුකර පැද්දීම', 'கணுக்கால் ஊசல்'], ankle_roll: ['ankle side', 'වළලුකර පැත්ත', 'கணுக்கால் பக்கம்'], shoulder_pitch: ['shoulder swing', 'උරහිස පැද්දීම', 'தோள் ஊசல்'], shoulder_roll: ['shoulder side', 'උරහිස පැත්ත', 'தோள் பக்கம்'], shoulder_yaw: ['shoulder turn', 'උරහිස හැරීම', 'தோள் திருப்பம்'], elbow: ['elbow', 'වැලමිට', 'முழங்கை'] }
export const joint = (n: string) => {
  const i = lang === 'si' ? 1 : lang === 'ta' ? 2 : 0
  if (n === 'head_yaw') return ['Head turn', 'හිස හැරීම', 'தலை திருப்பம்'][i]
  if (n === 'head_pitch') return ['Head nod', 'හිස වැනීම', 'தலை அசைவு'][i]
  return `${SIDE[n[0] as 'l' | 'r'][i]} ${PART[n.slice(2)][i]}`
}
