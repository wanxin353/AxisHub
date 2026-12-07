const http=require('http'),fs=require('fs'),path=require('path'),cp=require('child_process');
const root=path.resolve(__dirname,'..'),modelRoot=path.join(root,'建模','urdf');
function readHardwareConfig(){
  // start.bat launches the packaged controller when present.
  const deployed=path.join(root,'6轴机械臂','dist','ArmConsole','config','robot.json');
  const source=path.join(root,'6轴机械臂','config','robot.json');
  return fs.readFileSync(!process.env.AXISHUB_FEEDBACK_PORT && fs.existsSync(deployed)?deployed:source,'utf8');
}
function scan(dir){return fs.existsSync(dir)?fs.readdirSync(dir,{withFileTypes:true}).flatMap(e=>e.isDirectory()?scan(path.join(dir,e.name)):e.name.toLowerCase().endsWith('.urdf')?[{name:path.relative(modelRoot,path.join(dir,e.name)),url:'/files/'+path.relative(root,path.join(dir,e.name)).split(path.sep).map(encodeURIComponent).join('/')}]:[]):[];}
const mime={'.html':'text/html; charset=utf-8','.js':'text/javascript','.mjs':'text/javascript','.json':'application/json','.urdf':'application/xml','.stl':'application/octet-stream'};
const server=http.createServer((req,res)=>{try{const url=new URL(req.url,'http://localhost');if(url.pathname==='/api/controller-move'){
  const port=process.env.AXISHUB_FEEDBACK_PORT;
  const token=process.env.AXISHUB_MOVE_TOKEN;
  if(!port||!token){res.writeHead(503);return res.end();}
  const origin='http://127.0.0.1:'+server.address().port;
  if(req.method!=='POST'||req.headers.origin!==origin||
     req.headers['content-type']!=='application/json'){
    res.writeHead(403);return res.end();
  }
  const size=Number(req.headers['content-length']);
  if(!Number.isInteger(size)||size<1||size>1024){res.writeHead(400);return res.end();}
  const upstream=http.request({hostname:'127.0.0.1',port,path:'/move',method:'POST',
    headers:{Authorization:token,'Content-Length':size},timeout:2000},reply=>{
    res.writeHead(reply.statusCode);
    reply.pipe(res);
  });
  upstream.on('timeout',()=>upstream.destroy());
  upstream.on('error',()=>{if(!res.headersSent)res.writeHead(503);res.end();});
  req.pipe(upstream);
  return;
}if(url.pathname==='/api/controller-feedback'){
  res.setHeader('Cache-Control','no-store');
  const port=process.env.AXISHUB_FEEDBACK_PORT;
  if(!port){res.writeHead(503);return res.end('Controller not attached');}
  const upstream=http.get({hostname:'127.0.0.1',port,path:'/feedback',timeout:1500},reply=>{
    res.writeHead(reply.statusCode,{'Content-Type':'application/json'});
    reply.pipe(res);
  });
  upstream.on('timeout',()=>upstream.destroy());
  upstream.on('error',()=>{if(!res.headersSent)res.writeHead(503);res.end();});
  return;
}if(url.pathname==='/api/gripper-position'){
  const angles=url.searchParams.getAll('deg');
  if(angles.length!==6 || angles.some(v=>!v.trim() || !Number.isFinite(Number(v)))){res.writeHead(400);return res.end('请输入六个角度');}
  cp.execFile('python',[path.join(__dirname,'gripper_fk.py'),...angles.map(v=>String(Number(v)))],{windowsHide:true,timeout:10000},(error,out)=>{
    res.setHeader('Content-Type',error?'text/plain; charset=utf-8':'application/json');
    if(error){res.statusCode=500;return res.end('计算失败，请检查 Python、NumPy 和工具点配置');}
    res.end(out);
  });return;
}if(url.pathname==='/api/config'){res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type','application/json');return res.end(readHardwareConfig());}if(url.pathname==='/api/models'){res.setHeader('Content-Type','application/json');return res.end(JSON.stringify(scan(modelRoot)));}const files=url.pathname.startsWith('/files/'),base=files?modelRoot:__dirname;const p=files?path.resolve(root,decodeURIComponent(url.pathname.slice(7))):path.resolve(__dirname,'.'+decodeURIComponent(url.pathname==='/'?'/index.html':url.pathname));const relative=path.relative(base,p);if(relative.startsWith('..')||path.isAbsolute(relative)){res.writeHead(403);return res.end('Forbidden');}fs.stat(p,(err,stat)=>{if(err||!stat.isFile()){res.writeHead(404);return res.end('Not found');}res.setHeader('Content-Type',mime[path.extname(p)]||'application/octet-stream');fs.createReadStream(p).pipe(res);});}catch(e){res.writeHead(400);res.end('Bad request');}});
server.listen(0,'127.0.0.1',()=>{const url='http://127.0.0.1:'+server.address().port;console.log(url);if(!process.argv.includes('--no-open'))cp.spawn('explorer.exe',[url],{windowsHide:true});});
