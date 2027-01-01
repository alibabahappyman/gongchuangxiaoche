const assert=require('node:assert/strict');
const html=require('node:fs').readFileSync(__dirname+'/../stm32-debug-console-v2.html','utf8');
const js=html.split('<script id="nano-script">')[1].split('</script>')[0];
new Function(js);
const login=js.slice(js.indexOf('function loginFailure('),js.indexOf('join.onclick=async()=>'));
async function run(statuses,cancel=false){
 const attempt=new AbortController(),error={},origin='https://8.217.153.127';
 let calls=0;
 const fetch=async()=>{
  const status=statuses[calls++];
  assert.ok(status);
  return {status,ok:status===200,json:async()=>status===200?{token:'session.test'}:{}};
 };
 const timer=(fn,ms)=>ms===12000?null:setTimeout(()=>cancel?attempt.abort():fn(),0);
 const fn=new Function('fetch','location','consoleOrigin','client','error','setTimeout',login+';return loginWithRetry')(fetch,{origin},origin,'test',error,timer);
 const token=await fn('test','test',attempt);
 assert.equal(calls,statuses.length);
 assert.equal(token,statuses.includes(200)?'session.test':undefined);
}
(async()=>{
 await run([502,504,503,200]);
 for(const code of [401,403,429])await run([code]);
 await run([502],true);
 console.log('Login retry, rejection, rate limit and cancel passed');
})().catch(e=>{console.error(e);process.exitCode=1});
