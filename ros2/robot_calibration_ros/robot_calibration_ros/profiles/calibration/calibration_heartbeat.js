// Schedule heartbeats outside rendering callbacks. Browser-wide stalls can still
// interrupt transport and must remain subject to the server's watchdog.
// Closing the page destroys this worker; the server's original watchdog then stops.
let session=null,generation=0,rejectedKey=null;
const endpoint=new URL(self.location.href).searchParams.get('api')==='reconstruction'?'/api/reconstruction/heartbeat':'/api/calibration/heartbeat';
self.postMessage({ready:true});
self.onmessage=({data})=>{
  if(data.session_key&&data.session_key===rejectedKey)return;
  if(data.session_key===session?.session_key&&data.robot_id===session?.robot_id)return;
  generation++;session=data.session_key?data:null;
};
async function heartbeat(){
  const sent=session,epoch=generation;
  if(sent){
    try{
      const response=await fetch(endpoint,{
        method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({request_id:crypto.randomUUID(),...sent}),
        signal:AbortSignal.timeout(800),
      });
      const value=await response.json();
      if(!response.ok)throw Error(value.error||'heartbeat rejected');
      if(epoch===generation)self.postMessage({session_key:sent.session_key,ok:true,timestamp:Date.now()});
    }catch(error){
      if(epoch===generation){session=null;rejectedKey=sent.session_key;generation++;self.postMessage({session_key:sent.session_key,ok:false,error:error.message});}
    }
  }
  setTimeout(heartbeat,350);
}
heartbeat();
