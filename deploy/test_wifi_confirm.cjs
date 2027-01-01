const assert = require('node:assert/strict');
const vm = require('node:vm');
const {test} = require('node:test');
const src = require('fs').readFileSync(__dirname+'/wifi_panel.html','utf8').split('<script>')[1].split('</script>')[0];
const setup = 'https://192.168.77.1:18443';
const tick = () => new Promise(resolve=>setImmediate(resolve));
async function panel(reply){
 const ui = {}, timers=[];
 const element = () => ({value:'',style:{},dataset:{},elements:[],parentElement:{},nextElementSibling:{},
   close(){},reset(){},setCustomValidity(){},replaceChildren(){},scrollIntoView(){},querySelectorAll(){return []}});
 const ok = data=>({ok:true,status:200,json:async()=>data});
 const context = vm.createContext({
   document:{getElementById:id=>ui[id]??=element()},location:{origin:setup},crypto,AbortSignal,TypeError,
   setInterval(){},setTimeout(fn){timers.push(fn)},clearTimeout(){},Date:{now:()=>0},
   async fetch(url,opts){
    if(url.includes('/login/'))return ok({token:'session.test'});
    if(url==='/camera/logout/front')return ok({});
    if(url==='/camera/wifi/front'){
     if(JSON.parse(opts.body).action==='add')throw new TypeError('offline');
     return ok({saved:[],nearby:[],vision:'match'});
    }
    assert.equal(url,'https://8.217.153.127/wifi-confirm');
    assert.equal(opts.headers['X-Camera-Key'],'session.test');
    assert.deepEqual(JSON.parse(opts.body),{action:'status'});
    return reply(ok);
   }
 });
 vm.runInContext(src,context);
 ui.user.value='电控1';
 await ui.signin.onsubmit({preventDefault(){}});
 assert.match(ui.hint.textContent,/已登录 · 电控1 · 离线配网/);
 await vm.runInContext("call('add',{ssid:'Redmi'})",context);
 await tick();
 assert.equal(ui.lost.hidden,false);
 return {ui,timers,context};
}
for(const ssid of ['Redmi','vivo']){
 test('确认 '+ssid,async()=>{
  const {ui}=await panel(ok=>ok({data:{connected:true,ssid,ip:'10.0.0.4'}}));
  assert.match(ui.confirmTitle.textContent,ssid==='Redmi'?/已连上「Redmi」/:/实际连上「vivo」.*Redmi/);
  assert.match(ui.confirmHelp.textContent,/10.0.0.4/);
 });
}
test('未授权',async()=>{
 const {ui}=await panel(()=>({status:403}));
 assert.match(ui.confirmTitle.textContent,/未能验证/);
});
test('无 IP 时超时不报成功',async()=>{
 const {ui,timers,context}=await panel(ok=>ok({connected:true,ssid:'Redmi'}));
 context.Date.now=()=>91000;
 await timers.pop()();
 assert.match(ui.confirmTitle.textContent,/暂未确认/);
});
test('退出后忽略迟到的响应',async()=>{
 let done;
 const {ui}=await panel(ok=>new Promise(resolve=>{done=()=>resolve(ok({connected:true,ssid:'Redmi',ip:'10.0.0.4'}))}));
 ui.logout.onclick();done();await tick();
 assert.equal(ui.network.hidden,true);
 assert.equal(ui.confirmTitle.textContent,'');
});
