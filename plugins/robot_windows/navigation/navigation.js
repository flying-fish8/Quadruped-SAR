/* Read-only Webots WWI + local HTTP dashboard; no external runtime assets. */
'use strict';
(() => {
  const $=id=>document.getElementById(id),canvas=$('map'),ctx=canvas.getContext('2d');
  const names={flow_prepare:'减速进入右侧通行带',flow_passing:'双方减速并行通过',peer_detour:'队友过近 / 先移开再规划',traffic_replan:'让行受阻 / 释放路线重规划',link_wait:'通信超时 / 停车',priority_wait:'等待队友让行',yielding:'让行 / 侧移或后退',yield_hold:'已让行 / 等待通过',yield_blocked:'无安全让行路线 / 停车',passing:'已取得通行权',unavailable:'任务已释放 / 停车',wall_clearance:'静态障碍 / 平移腾出转向空间',team_idle:'暂无可执行前沿',peer_wait:'等待队友 / 安全停车',replanning:'路径失效 / 重新规划',tracking:'路径跟踪',backoff:'后退重试',arrived:'到达 / 保持',sensor_stop:'雷达失联 / 停车',blocked:'无可行路径',stalled:'停滞 / 已停车',manual_stop:'人工停止 / 建图暂停',manual:'手动控制 / 建图暂停',initializing:'初始化',fault:'姿态保护',survey:'按需观察',recon:'近处补充观察',motion_blocked:'运动恢复失败 / 已停车',exploring:'前沿探索',approaching:'接近 Victim',confirming:'停稳 / 视觉确认',aligning:'对准 Victim',search_complete:'探索结束',search_blocked:'地图断连 / 已停车'};
  let latest=null,shown=null,received=0,frozen=false,follow=false,report=null;
  Object.assign(names,{gait:'普通步态',fall_assessment:'倾倒 / 检查恢复条件',self_righting:'自主起身',gait_restart:'恢复普通步态',
    recovery_envelope_wait:'为队友起身让出空间',recovery_gait_restart:'起身后恢复普通步态',
    terrain_assessment:'核对地形与支撑',terrain_lower:'降低机身',traversing:'执行地形技能',
    terrain_settle:'低姿停稳',terrain_stand:'恢复站姿',
    operator_navigation:'外部导航',operator_search:'外部搜索',operator_skill:'外部技能',team_overview:'团队总览'});
  let pickPoint=null, operatorLabels=[], operatorGoals=[];
  const skillReasons={imu_fall:'IMU 检测到倾倒',prone:'俯卧',side:'侧躺',back:'仰躺',
    peer_clearance:'队友进入起身范围或通信过期',insufficient_clearance:'起身净空不足',
    stale_map:'起身空间缺少近期观测',four_feet_supported:'四脚支撑已确认',replan_after_fall:'已恢复行走，重新规划',
    skill_side_sweep:'按侧躺方向检查起身空间',skill_full_sweep:'检查完整起身空间',
    righting_failed:'起身未能完成',observed_low_roof:'观察到低顶净空',observed_low_step:'观察到低台阶',
    terrain_passed:'地形技能已完成',monitoring:'监测中',terrain_four_feet:'四足停稳，允许降低机身',
    learned_low_gait:'低姿 RL 步态接管',terrain_aft_clear:'后侧净空确认',terrain_exit_supported:'低姿停稳后请求站起',
    terrain_standing:'站稳后交回普通步态',terrain_alignment:'姿态或航向偏差触发停车',
    roof_clearance_unverified:'未能核实顶板净空',
    terrain_roof_margin:'机身顶端余量不足',terrain_sensor_stale:'低位雷达观测过期',
    terrain_peer_clearance:'队友进入低姿通行范围',terrain_no_progress_or_exit:'低姿无进展或未确认出口',
    observed_active_step:'雷达确认低台阶',observed_low_roughness:'雷达观察到低矮碎石',
    step_support_verified:'进入前四足停稳',active_step_policy:'跨阶策略接管',
    step_rear_support_established:'两只后足已在高处承重',step_level_ground_restored:'后足已跨过碎石并踏回平地',
    step_exit_supported:'四足支撑稳定，开始站起',step_upright:'站稳，准备恢复普通步态',
    active_step_passed:'跨阶完成，已恢复普通步态',step_peer_clearance:'前方通行范围或队友通信不安全',
    step_alignment:'姿态或航向偏差触发停车',step_new_obstacle:'雷达发现近距离障碍',
    step_sensor_stale:'低位雷达观测过期',step_entry_support:'进入前四足未停稳',
    step_contact_guard:'支撑或姿态保护触发',step_motion_timeout:'跨阶超时或停滞',
    step_lower_failed:'未完成降低机身',step_exit_support:'退出时四足未停稳',
    step_stand_failed:'未恢复站姿',step_handoff_failed:'普通步态交接超时',
    step_policy_inference:'跨阶推理失败',step_emergency:'急停已触发'};
  const colors={'sduog-a':'#7654c5','sduog-b':'#0c83bb','rosbot-c':'#cb642f'};
  const robotCards=new Map();
  const acceptance=window.NAV_ACCEPTANCE;
  let view={cx:3.45,cy:3.65,width:7.2};const layers={scan:true,rays:true,inflation:true,expanded:true,path:true,trail:true,coverage:true};
  let searchView=false,fit=true,cameraSource='';const cameraImage=new Image();
  const transform=(x,y)=>{const s=canvas.width/view.width;return [canvas.width/2+(x-view.cx)*s,canvas.height/2-(y-view.cy)*s]};
  function fitMap(data){
    const m=data?.map;
    if(!m)return;
    let x0=m.nx,y0=m.ny,x1=-1,y1=-1;
    for(let c=0;c<m.grid.length;c++){
      if(m.grid[c]==='0')continue;
      const x=c%m.nx,y=Math.floor(c/m.nx);
      x0=Math.min(x0,x);x1=Math.max(x1,x);y0=Math.min(y0,y);y1=Math.max(y1,y);
    }
    if(x1<0){x0=y0=0;x1=m.nx-1;y1=m.ny-1;}
    view={cx:m.xmin+(x0+x1+1)*m.resolution*.5,cy:m.ymin+(y0+y1+1)*m.resolution*.5,
      width:Math.max(3.,(x1-x0+1)*m.resolution+1.1,((y1-y0+1)*m.resolution+1.1)*canvas.width/Math.max(1,canvas.height))};
  }
  function accept(data){
    if(data.schema!==1||!data.map||data.map.grid.length!==data.map.nx*data.map.ny)return;
    if(latest && data.time+.4<latest.time){shown=null;report=null;}
    if(data.rescue){
      $('vision-link').hidden=false;
      if(!frozen&&fit&&(!searchView||data.time<15))fitMap(data);
      if(data.scans>=8)searchView=true;
    }
    latest=data;received=Date.now();if(!frozen)shown=data;draw();
  }
  const typeName = type => type === 'wheeled' ? '轮式 ROSbot' : '四足 SDUog';
  const translated = state => names[state] || state || '等待数据';
  const targetLabel = id => 'T'+String(id).padStart(2,'0');
  function targetClaim(data,id,position){
    if(!data.teamTargets)return '目标';
    const number=data.teamTargets.active[id];
    if(number==null)return '待关联线索';
    if(position){
      const mark=data.teamTargets.marks.find(v=>v.id===number);
      if(!mark||Math.hypot(mark.x-position[0],mark.y-position[1])>=.60)return '待关联线索';
    }
    return targetLabel(number);
  }
  function fleetCards(data,team=data.team){
    const box=$('fleet-cards');
    box.hidden=false;
    const peers=team?.peers??(team?.peer?[{...team.peer,id:team.peer_id}]:[]);
    const byId=data.overview?new Map(Object.entries(data.robots)):
      new Map([[team.id,{...team,state:data.state,fresh:true,skill:data.skill}],...peers.map(p=>[p.id,p])]);
    const ids=window.NAV_MEMBERS||[...byId.keys()];
    for(const id of ids){
      const robot=byId.get(id);
      let card=robotCards.get(id);
      if(!card){
        card=document.createElement('button');card.type='button';card.className='robot-card';
        card.dataset.robot=id;
        card.style.setProperty('--robot-color', colors[id]??'#9b9aec');
        const dot=document.createElement('span');dot.className='robot-dot';dot.setAttribute('aria-hidden','true');
        const title=document.createElement('strong');title.textContent=id;
        const model=document.createElement('span');model.className='robot-model';title.append(model);
        const info=document.createElement('span');info.className='robot-info';
        card.append(dot,title,info);box.append(card);robotCards.set(id,card);
        card.onclick=()=>{const select=$('robot-select');if(select.value!==id){select.value=id;select.dispatchEvent(new Event('change'));}};
      }
      card.disabled=!window.NAV_TEAM;
      card.setAttribute('aria-pressed',String(id===team?.id));
      card.querySelector('.robot-model').textContent=typeName(robot?.type??(id==='rosbot-c'?'wheeled':'legged'));
      const activity=robot?.fresh?translated(robot.state):data.overview?(robot?'遥测过期':'等待遥测'):
        (robot?'无线电数据过期':'等待无线电数据');
      const assignment=!robot?.fresh?'':robot.claim?.kind==='V'?' · 认领 '+targetClaim(data,id,robot.claim.target):robot.claim?.kind==='F'?' · 认领前沿':'';
      const skill=robot?.skill && skillReasons[robot.skill.reason];
      card.querySelector('.robot-info').textContent=activity+assignment+(skill?' · '+skill:'');
    }
  }
  function drawFleet(data, team) {
    fleetCards(data,team);
    const claim = (c,id) => c?.kind && c.kind !== 'N' ?
      `${c.kind === 'V' ? (id?targetClaim(data,id,c.target):'目标线索') : '前沿'} (${c.target.map(x=>x.toFixed(2)).join(', ')}) · 预计 ${(c.cost/.20).toFixed(1)} s` : '暂无认领';
    $('team-self').textContent = `${team.id} · ${typeName(team.type)} · ${names[data.state] || data.state}`;
    $('team-peer').textContent = '队友 · 路径竞价与通行';
    $('team-link').textContent = team.peers.length ? '' : '等待队友消息';
    $('team-link').classList.remove('expired');
    $('team-assignment').hidden = false;
    $('team-assignment').textContent = `本机 ${claim(team.claim,team.id)} · 队友补充 ${data.rescue.received_map_cells} 格地图、${data.rescue.received_coverage_cells} 格覆盖 · 让出任务 ${data.rescue.claim_conflicts} 次`;
    const peers = $('team-clues');
    peers.replaceChildren();
    for (const robot of team.peers) {
      const color = colors[robot.id] ?? '#c084fc';
      const row = document.createElement('li');
      row.textContent = `${robot.id} · ${typeName(robot.type)} · ${robot.fresh ? translated(robot.state)+' · '+claim(robot.claim,robot.id) : '通信过期'}`;
      if (robot.opponent !== 'none') row.textContent += ` · 与 ${robot.opponent} 会车`;
      if (robot.fresh && robot.offer.kind !== 'N') row.textContent += ` · 转交 ${claim(robot.offer)}`;
      peers.appendChild(row);
      const at = transform(...robot.pose);
      ctx.save();
      ctx.globalAlpha = robot.fresh ? 1 : .45;
      ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2;
      if(layers.trail && robot.trace.length > 1){
        ctx.setLineDash([5,4]);ctx.beginPath();
        robot.trace.forEach((p,i)=>i?ctx.lineTo(...transform(...p)):ctx.moveTo(...transform(...p)));
        ctx.stroke();ctx.setLineDash([]);
      }
      ctx.beginPath();ctx.arc(...at,8,0,Math.PI*2);ctx.moveTo(...at);
      ctx.lineTo(...transform(robot.pose[0]+.35*Math.cos(robot.pose[2]),robot.pose[1]+.35*Math.sin(robot.pose[2])));
      ctx.stroke();ctx.fillText(robot.id,at[0]+12,at[1]-8);
      if(robot.fresh && robot.claim.kind !== 'N'){
        const [x,y]=transform(...robot.claim.target);ctx.strokeRect(x-8,y-8,16,16);
      }
      ctx.restore();
    }
    if(team.claim.kind !== 'N'){
      const [x,y]=transform(...team.claim.target);ctx.strokeStyle='#22d3ee';ctx.strokeRect(x-8,y-8,16,16);
    }
    ctx.fillStyle=colors[team.id] ?? '#0e7490';
    const [x,y]=transform(...data.pose);
    ctx.fillText(team.id,x+13,y-8);
  }
  function drawTeam(data) {
    const team = data.team;
    if (!team) return;
    $('team-panel').hidden = false;
    $('team-self').textContent = `${team.id} · 本机 · ${names[data.state] || data.state}`;
    $('team-counts').textContent = `发送 ${team.sent} · 接收 ${team.received} · 丢弃 ${team.rejected}`;
    if (team.peers) {drawFleet(data,team);return;}
    if(window.NAV_TEAM)fleetCards(data,team);
    $('team-peer').textContent = `${team.peer_id} · 收到的队友状态`;
    $('team-clues').replaceChildren();
    const p = team.peer;
    $('team-assignment').hidden = !team.cooperative;
    if (team.cooperative) {
      const claim = (c,id) => c && c.kind !== 'N'
        ? `${c.kind === 'V' ? (id?targetClaim(data,id,c.target):'目标线索') : '前沿'} (${c.target.map(x=>x.toFixed(2)).join(', ')}) · 路径 ${c.cost.toFixed(2)} m`
        : '暂无认领';
      $('team-assignment').textContent = `融合地图 · 队友补充 ${data.rescue?.received_map_cells ?? 0} 格占据、${data.rescue?.received_coverage_cells ?? 0} 格覆盖 · 本机 ${claim(team.claim,team.id)} · 队友 ${p?.fresh ? claim(p.claim,team.peer_id) : '等待更新'} · 已让出 ${data.rescue?.claim_conflicts ?? 0} 次`;
      if (p?.fresh && p.offer?.kind !== undefined && p.offer.kind !== 'N')
        $('team-assignment').textContent += ` · 队友交接 ${claim(p.offer)}`;
      if (layers.trail && team.peer_trace?.length > 1){
        ctx.save();ctx.strokeStyle='#a78bfa';ctx.lineWidth=2;ctx.setLineDash([5,4]);ctx.beginPath();
        team.peer_trace.forEach(([x,y],i)=>i?ctx.lineTo(...transform(x,y)):ctx.moveTo(...transform(x,y)));
        ctx.stroke();ctx.restore();
      }
      for (const c of [team.claim,p?.fresh?p.claim:null]){
        if(!c || c.kind==='N') continue;
        const [x,y]=transform(...c.target);
        ctx.strokeStyle=c===team.claim?'#22d3ee':'#a78bfa';
        ctx.strokeRect(x-8,y-8,16,16);
      }
    }
    if (!p) {
      $('team-link').textContent = '等待队友消息';
      return;
    }
    $('team-link').textContent = `${p.fresh ? '最近收到' : '消息过期'} ${p.age.toFixed(1)} s · #${p.sequence} · ${names[p.state] || p.state} · (${p.pose[0].toFixed(2)}, ${p.pose[1].toFixed(2)}) m`;
    $('team-link').classList.toggle('expired', !p.fresh);
    for (const clue of p.clues) {
      const row = document.createElement('li');
      const label=data.teamTargets?'无线电原始线索':`本机收到的 V${clue.id}`;
      row.textContent = `${team.peer_id} · ${label} · ${clue.confirmed ? '确认' : '观测'} · (${clue.x.toFixed(2)}, ${clue.y.toFixed(2)}) m`;
      $('team-clues').appendChild(row);
    }
    if (!p.fresh) return;
    const peer = transform(p.pose[0], p.pose[1]);
    ctx.strokeStyle = '#a78bfa';
    ctx.fillStyle = '#a78bfa';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(...peer, 8, 0, Math.PI * 2);
    ctx.moveTo(...peer);
    ctx.lineTo(...transform(p.pose[0]+.35*Math.cos(p.pose[2]), p.pose[1]+.35*Math.sin(p.pose[2])));
    ctx.stroke();
    ctx.font = 'bold 13px sans-serif';
    ctx.fillText(team.peer_id, peer[0]+13, peer[1]-8);
    const self = transform(data.pose[0], data.pose[1]);
    ctx.fillStyle = '#0e7490';
    ctx.fillText(team.id, self[0]+13, self[1]-8);
  }
  function legacyVictimView(rescue){
    // Archived frames predate the controller's shared display data.
    const local=rescue.victims.filter(v=>v.confirmed), marks=[];
    const overlaps=(x,y)=>marks.some(v=>v.confirmed&&Math.hypot(v.x-x,v.y-y)<.60);
    for(const v of local)if(!overlaps(v.x,v.y))marks.push(v);
    for(const [x,y] of rescue.peer_confirmed||[]){
      if(!overlaps(x,y))marks.push({x,y,confirmed:true,peer:true});
    }
    const team_confirmed=marks.length;
    for(const v of rescue.victims)if(!v.confirmed&&!overlaps(v.x,v.y))marks.push(v);
    return {local_confirmed:local.length,team_confirmed,marks};
  }
  function drawVictims(data){
    const registry=data.teamTargets;
    const {local_confirmed,team_confirmed,marks}=registry?{
      marks:registry.marks,
      local_confirmed:registry.marks.filter(v=>v.confirmed_by.includes(data.team?.id)).length,
      team_confirmed:registry.marks.filter(v=>v.status==='confirmed').length
    }:(data.victim_view??legacyVictimView(data.rescue));
    const cooperative=!!data.team?.cooperative;
    const review=registry?marks.filter(v=>v.status==='review').length:0;
    $('victim-count-label').textContent=registry?'疑似线索':'已知目标';
    $('victim-count').textContent=registry?marks.length-team_confirmed-review:marks.length;
    $('local-confirmed-stat').hidden=!!data.overview;
    $('local-confirmed').textContent=local_confirmed;
    $('team-confirmed').textContent=team_confirmed;
    $('team-confirmed-label').textContent=registry?'团队确认':'团队确认（本机已知）';
    $('team-confirmed-stat').hidden=!registry&&!cooperative;
    $('team-confirmations').hidden=!!registry||!cooperative;
    if(!registry)$('team-confirmations').textContent=`本机已知的团队去重确认 ${team_confirmed} · 本机确认 ${local_confirmed} · 无线电补充 ${marks.filter(v=>v.peer).length}`;
    const container=$('victims');container.replaceChildren();
    if(!marks.length)container.textContent='暂无目标观测';
    for(const v of marks){
      const confirmed=registry?v.status==='confirmed':v.confirmed;
      const label=registry?targetLabel(v.id):v.peer?'无线电确认':'V'+v.id;
      const row=document.createElement('div');row.className='victim'+(confirmed?' confirmed':'');
      let status=confirmed?(v.peer?'队友已确认':'本机已确认'):v.remote_only?'队友线索':v.reacquiring?'等待重观测':'已发现';
      if(registry){
        row.dataset.targetId=label;row.dataset.status=v.status;
        status=confirmed?'已确认 · 确认者 '+v.confirmed_by.join('、'):
          (v.status==='review'?'待复核':'疑似')+' · 观测者 '+v.observed_by.join('、');
      }
      row.textContent=`${label} · ${status} · ${v.x.toFixed(2)}, ${v.y.toFixed(2)} m`;container.append(row);
      if(v.status==='review'||(!registry&&!layers.coverage))continue;
      const [x,y]=transform(v.x,v.y);ctx.save();ctx.translate(x,y);
      ctx.lineWidth=2;ctx.strokeStyle='#172a38';ctx.fillStyle=confirmed?'#73e0bc':'#f5b65e';
      ctx.beginPath();
      if(confirmed)ctx.arc(0,0,10,0,Math.PI*2);
      else {ctx.moveTo(0,-9);ctx.lineTo(9,0);ctx.lineTo(0,9);ctx.lineTo(-9,0);ctx.closePath();}
      ctx.fill();ctx.stroke();
      if(confirmed){ctx.beginPath();ctx.moveTo(-4,0);ctx.lineTo(-1,3);ctx.lineTo(5,-4);ctx.stroke();}
      ctx.font='600 12px sans-serif';ctx.lineWidth=3;ctx.strokeText(label,13,-7);ctx.fillStyle='#f1fbff';ctx.fillText(label,13,-7);ctx.restore();
    }
  }
  function drawPosition(pose,color){
    ctx.save();ctx.translate(...transform(...pose));ctx.rotate(-pose[3]);ctx.fillStyle=color;
    ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(16,0);ctx.lineTo(-9,-9);
    ctx.lineTo(-5,0);ctx.lineTo(-9,9);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();
  }
  function drawOverview(data,path){
    fleetCards(data);
    const robots=Object.entries(data.robots);
    $('team-self').textContent='团队遥测';
    $('team-counts').textContent=`${robots.filter(([,robot])=>robot.fresh).length} / ${window.NAV_MEMBERS.length} 台更新中`;
    $('team-peer').textContent='当前认领';
    $('team-link').textContent='';$('team-link').classList.remove('expired');
    $('team-assignment').hidden=true;
    $('team-clues').replaceChildren();
    for(const [id,robot] of robots){
      const color=colors[id]??'#9b9aec';
      const [x,y]=transform(...robot.pose);
      ctx.save();
      ctx.globalAlpha=robot.fresh?1:.45;
      if(layers.trail)path(robot.trajectory,color,3);
      drawPosition(robot.pose,color);
      ctx.font='600 13px sans-serif';ctx.fillStyle=color;ctx.fillText(id,x+13,y-8);
      ctx.restore();
      const kind=robot.claim?.kind;
      if(!robot.fresh||!kind||kind==='N')continue;
      const row=document.createElement('li');
      row.textContent=id+' · '+(kind==='V'?targetClaim(data,id,robot.claim.target):'探索前沿');
      $('team-clues').appendChild(row);
      const [gx,gy]=transform(...robot.claim.target);ctx.strokeStyle=color;ctx.strokeRect(gx-8,gy-8,16,16);
    }
    if(!$('team-clues').children.length)$('team-link').textContent='暂无认领';
  }
  function draw(){
    const d=shown;if(!d){ctx.fillStyle='#1b293b';ctx.fillRect(0,0,canvas.width,canvas.height);ctx.fillStyle='#91a6bb';ctx.font='20px sans-serif';ctx.fillText('等待机器人发布雷达与规划数据…',35,60);return;}
    if(follow&&d.pose){view.cx=d.pose[0];view.cy=d.pose[1];}
    const m=d.map,s=canvas.width/view.width,cell=m.resolution*s;
    ctx.fillStyle='#1b293b';ctx.fillRect(0,0,canvas.width,canvas.height);
    const rect=(c,color)=>{const [x,y]=transform(m.xmin+(c%m.nx)*m.resolution,m.ymin+(Math.floor(c/m.nx)+1)*m.resolution);if(x+cell<0||x>canvas.width||y+cell<0||y>canvas.height)return;ctx.fillStyle=color;ctx.fillRect(x,y,Math.ceil(cell)+.2,Math.ceil(cell)+.2)};
    for(let c=0;c<m.grid.length;c++)rect(c,m.grid[c]==='2'?'#050c17':m.grid[c]==='1'?'#dde7ec':'#293548');
    if(d.terrain && layers.coverage)for(const c of d.terrain)rect(c,'#d0a45c');
    if(layers.inflation)for(const c of d.inflated??[])if(m.grid[c]!=='2')rect(c,'#b88d54');
    if(layers.expanded){ctx.globalAlpha=.43;for(const c of d.expanded??[])if(m.grid[c]!=='2')rect(c,'#5096d2');ctx.globalAlpha=1;}
    if(d.rescue&&layers.coverage){ctx.globalAlpha=.18;for(const c of d.rescue.covered)if(m.grid[c]==='1')rect(c,'#10b981');ctx.globalAlpha=1;for(const c of d.rescue.frontiers??[]){const [x,y]=transform(m.xmin+(c%m.nx+.5)*m.resolution,m.ymin+(Math.floor(c/m.nx)+.5)*m.resolution);ctx.fillStyle='#a78bfa';ctx.fillRect(x-2,y-2,4,4);}}
    const path=(points,color,width)=>{if(points.length<2)return;ctx.beginPath();points.forEach((p,i)=>{const v=transform(p[0],p[1]);i?ctx.lineTo(...v):ctx.moveTo(...v)});ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();};
    if(d.overview)drawOverview(d,path);
    else {
      const origin=transform(...(d.scan_origin??d.pose));
      if(layers.rays){ctx.strokeStyle='#0891b266';ctx.lineWidth=1;ctx.beginPath();d.scan.forEach((p,i)=>{if(i%9===0){ctx.moveTo(...origin);ctx.lineTo(...transform(p[0],p[1]));}});ctx.stroke();}
      if(layers.scan)for(const p of d.scan){const a=transform(p[0],p[1]);ctx.fillStyle=p[2]?'#06b6d4':'#52a892';ctx.fillRect(a[0]-1.5,a[1]-1.5,3,3);}
      const color=colors[d.team?.id]||'#147e84';
      if(layers.trail)path(d.trajectory,color,3);
      if(layers.path&&d.path.length){
        path(d.path,'#473b2b',5);path(d.path,'#efbd64',3);
        ctx.strokeStyle='#947024';ctx.lineWidth=2;ctx.beginPath();ctx.arc(...transform(...d.goal),11,0,Math.PI*2);ctx.stroke();
      }
      drawPosition(d.pose,color);
      drawTeam(d);
    }
    $('map-panel').classList.toggle('overview',!!d.overview);
    $('focus').hidden=$('follow').hidden=$('readouts').hidden=!!d.overview;
    if(d.rescue){const r=d.rescue;$('rescue-panel').hidden=false;$('vision-panel').hidden=false;
      $('vision-grid').classList.toggle('overview',!!d.overview);
      $('camera').hidden=!!d.overview;
      $('vision-title').textContent=d.overview?'团队目标':'相机与 Victim';
      $('vision-source').textContent=d.overview?'汇总各机器人机载观测':'机载 RGB · 红色圆柱';
      $('vision-link').textContent=d.overview?'团队目标':'相机与目标';
      $('coverage-label').textContent=d.overview?'团队在线覆盖':'在线搜索覆盖';
      $('coverage').textContent=r.reachable?(100*r.searched/r.reachable).toFixed(1)+'%':'—';
      $('exploration-stat').hidden=!!d.overview;
      if(!d.overview)$('exploration').textContent=r.exploration_goals+' · 前沿 '+r.frontiers.length;
      const active=r.active?(d.teamTargets?targetClaim(d,d.team.id):'V'+r.active):'';
      $('rescue-state').textContent=d.overview?'团队总览':(d.team?.id||'SDUog')+(active?' · '+active:'');
      const reasons={startup:'初始建图',nearby_check:'检查附近未覆盖视野',reacquire:'重定位暂时丢失的目标',
        after_confirm:'确认后观察未覆盖方向',frontier:'观察探索区域',unreachable:'接近点暂不可达',
        blocked:'路径受阻后重新观察',peer_claim:'队友已认领该区域',motion_resume:'技能完成后重新观察'};
      const decision=$('search-decision');
      decision.textContent=['survey','recon'].includes(d.state)?reasons[r.survey_reason]||'补充在线视野':
        d.state==='replanning'&&!d.path.length?'当前观测地图中暂无可执行路径':
        d.state==='team_idle'?'暂无可执行前沿，等待队友或新增观测':'';
      decision.hidden=!decision.textContent;
      if(d.camera&&d.camera!==cameraSource){cameraSource=d.camera;cameraImage.onload=()=>{if(frozen)return;const c=$('camera').getContext('2d');c.drawImage(cameraImage,0,0,320,240);c.strokeStyle='#f97316';c.lineWidth=2;for(const b of r.detections)c.strokeRect(b[0],b[1],b[2]-b[0],b[3]-b[1]);};cameraImage.src=d.camera;}
    }
    if(d.rescue)drawVictims(d);
    for(const item of [...operatorLabels,...operatorGoals]){
      const [x,y]=transform(...item.point);
      ctx.fillStyle=item.color;
      ctx.fillRect(x-3,y-3,6,6);
      ctx.fillText(item.name,x+8,y-7);
    }
    ctx.fillStyle='#15263cdd';ctx.fillRect(14,14,168,31);ctx.fillStyle='#e5edf5';ctx.font='13px sans-serif';ctx.fillText('N ↑   GPS / IMU',24,35);
    const bar=1*s;ctx.strokeStyle='#cbd5e1';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(20,canvas.height-55);ctx.lineTo(20+bar,canvas.height-55);ctx.stroke();ctx.fillText('1 m',22,canvas.height-65);
    $('state').textContent=names[d.state]||d.state;
    $('state').dataset.state=d.state;
    const cooperative=d.overview?d.cooperative:d.team?.cooperative;
    $('map-source').textContent=d.overview?(cooperative?'团队融合栅格':'团队总览 · 浏览器叠加'):
      (cooperative?'融合栅格':'本机栅格')+(d.team?' · '+d.team.id:'');
    if(window.NAV_TEAM){
      const note=$('coordination-note');
      note.hidden=false;
      const independent=acceptance?.coordination==='independent'||!cooperative;
      note.textContent=independent?
        '独立模式：各机用自己的地图和覆盖规划。浏览器总览叠加各机观测，单机视角与总览可以不同，目标编号仍共用。':
        '协同模式：各机通过无线电融合占据与覆盖，交换认领和目标线索。单机地图会随消息到达而更新。';
    }
    $('skill-status').hidden=!d.skill;
    if(d.skill)$('skill-detail').textContent=translated(d.skill.state)+(d.skill.reason?' · '+(skillReasons[d.skill.reason]??d.skill.reason):'');
    $('time').textContent=d.time.toFixed(1)+' s';
    if(d.overview)return;
    $('distance').textContent=Math.hypot(d.pose[0]-d.goal[0],d.pose[1]-d.goal[1]).toFixed(2)+' m';$('plans').textContent=d.plans+' / '+d.expanded.length;$('known').textContent=(100*d.known/m.grid.length).toFixed(1)+'%';$('retries').textContent=d.recoveries;
    $('pose').textContent=`${d.pose[0].toFixed(2)}, ${d.pose[1].toFixed(2)} m / ${(d.pose[3]*180/Math.PI).toFixed(1)}°`;$('command').textContent=`${d.command[0].toFixed(2)} m/s · ${d.command[2].toFixed(2)} rad/s`;$('scans').textContent=d.scans+' / '+d.scan.length;$('frame').textContent=d.frame+(frozen?' · 显示冻结':'');
  }
  function connection(){const stale=!latest||Date.now()-received>2200;let text=latest?'数据已暂停 / 仿真可能已暂停':'等待控制器数据';if(!stale)text=frozen?'数据接收中 / 显示冻结':'实时数据接收中';if(acceptance?.telemetry===false)text='请在 Webots 窗口观察';if(report)text='评分已完成 · 可以关窗';$('led').className=stale&&!report?'stale':'live';$('connection').textContent=text;}
  function presentReport(){
    const footer=$('verdict'), complete=$('acceptance-complete');
    if(!report){
      delete footer.dataset.result;
      footer.textContent=acceptance?.kind==='manual'?'人工演示 · 无自动评分':'等待独立物理评分';
      complete.hidden=true;
      return;
    }
    const negative=acceptance?.kind==='lidar-fault'&&!report.passed;
    const outcome=negative?'expected':report.passed?'pass':'fail';
    const label=negative?'故障注入后导航未完成 · 请核对停车专项':
      report.passed?'物理验收通过':'本轮验收未通过';
    const total=report.victims_total??report.metrics?.victims_total;
    const confirmed=report.confirmed_unique??report.metrics?.confirmed_valid;
    const result=label+(total!==undefined?' · 独立确认 '+confirmed+'/'+total:'');
    footer.dataset.result=complete.dataset.result=outcome;
    footer.textContent=result+(report.errors?.length?' · '+report.errors.join('；'):'');
    if(acceptance){
      const message=result+'。本轮评分已完成，可以关闭 Webots 窗口。';
      if(complete.textContent!==message)complete.textContent=message;
      complete.hidden=false;
    }
    if(acceptance?.telemetry===false){
      const time=report.simulation_time_s??report.termination_time_s;
      if(Number.isFinite(time))$('time').textContent=time.toFixed(1)+' s';
    }
  }
  function resize(){const r=canvas.getBoundingClientRect();canvas.width=Math.round(r.width*devicePixelRatio);canvas.height=Math.round(r.height*devicePixelRatio);if(fit&&shown?.rescue)fitMap(shown);draw();}
  new ResizeObserver(resize).observe(canvas);
  for(const input of document.querySelectorAll('[data-layer]'))input.addEventListener('change',()=>{layers[input.dataset.layer]=input.checked;draw();});
  const setFollow=value=>{follow=value;$('follow').classList.toggle('active',value);$('follow').setAttribute('aria-pressed',String(value));};
  $('focus').onclick=()=>{fit=false;setFollow(false);view={cx:shown?.pose?.[0]??3.45,cy:shown?.pose?.[1]??3.65,width:5.5};draw();};
  $('full').onclick=()=>{fit=true;setFollow(false);fitMap(shown);draw();};
  $('follow').onclick=()=>{fit=false;setFollow(!follow);draw();};
  $('freeze').onclick=()=>{frozen=!frozen;$('freeze').classList.toggle('active',frozen);$('freeze').setAttribute('aria-pressed',String(frozen));$('freeze').textContent=frozen?'恢复显示':'冻结显示';if(!frozen)shown=latest;draw();};
  canvas.onwheel=e=>{e.preventDefault();fit=false;view.width=Math.max(2,Math.min(24,view.width*(e.deltaY>0?1.15:.87)));draw();};
  let drag=null;canvas.onpointerdown=e=>{
    if(pickPoint){
      const box=canvas.getBoundingClientRect(), scale=box.width/view.width;
      const point=[view.cx+(e.clientX-box.left-box.width/2)/scale,view.cy-(e.clientY-box.top-box.height/2)/scale];
      const callback=pickPoint;pickPoint=null;canvas.style.cursor='';callback(point.map(n=>Math.round(n*1000)/1000));return;
    }
    drag=[e.clientX,e.clientY,view.cx,view.cy];canvas.setPointerCapture(e.pointerId);fit=false;setFollow(false);
  };canvas.onpointerup=()=>drag=null;canvas.onpointermove=e=>{if(!drag)return;const scale=canvas.getBoundingClientRect().width/view.width;view.cx=drag[2]-(e.clientX-drag[0])/scale;view.cy=drag[3]+(e.clientY-drag[1])/scale;draw();};
  window.navigationCommandMap={
    pick(callback){pickPoint=callback;canvas.style.cursor='crosshair';},
    update(regions,tasks){
      operatorLabels=regions.filter(r=>r.source==='operator_map_label').map(r=>({...r,color:'#c4b5fd'}));
      operatorGoals=tasks.filter(t=>t.target&&['proposed','queued','running'].includes(t.state))
        .map(t=>({point:t.target,name:t.robot,color:t.state==='proposed'?'#fbbf24':'#f38f9a'}));
      draw();
    }
  };
  const native=location.pathname.includes('/robot_windows/');
  if(native){
    $('verdict').textContent='控制器实时视图；独立物理验收结果保存在本轮 report.json。';
    const name=new URLSearchParams(location.search).get('name')||'SDUog';
    const base=location.href.substring(0,location.href.indexOf('/robot_windows/')+1).replace(/^http/,'ws');
    function connect(){const socket=new WebSocket(base);socket.onopen=()=>socket.send('robot:'+name+':init robot window');socket.onmessage=e=>{for(const line of e.data.split('\n')){if(!line.startsWith('robot:'))continue;try{const envelope=JSON.parse(line.slice(6));if(envelope.name===name)accept(typeof envelope.message==='string'?JSON.parse(envelope.message):envelope.message);}catch(error){console.debug('Invalid navigation frame',error);}}};socket.onclose=()=>setTimeout(connect,1200);}
    connect();
  } else {
    if(window.NAV_INITIAL)accept(window.NAV_INITIAL);
    const selector = $('robot-select');
    if (window.NAV_TEAM) {
      $('team-panel').hidden = false;
      $('robot-picker').hidden = false;
      const members = window.NAV_MEMBERS || ['sduog-a','sduog-b'];
      selector.replaceChildren(new Option('团队总览','team'),...members.map(id=>new Option(id,id)));
      const sceneTitles = {'disaster-showcase':'研究站 · 综合搜救','disaster-quake':'地震研究站 · 综合搜救'};
      $('mission-title').textContent = sceneTitles[window.NAV_SCENE] ?? (members.length>2?'异构多机器人搜救':'双四足搜救');
      $('mission-context').textContent='Webots 仿真 · '+members.length+' 台机器人 · 机载 GPS / IMU';
      for(const layer of ['rays','inflation','expanded']){
        layers[layer]=false;document.querySelector('[data-layer="'+layer+'"]').checked=false;
      }
      selector.onchange = () => {
        latest = shown = null;
        frozen = false;
        fit=true;searchView=false;setFollow(false);
        $('freeze').classList.remove('active');
        $('freeze').setAttribute('aria-pressed','false');
        $('freeze').textContent = '冻结显示';
        $('camera').getContext('2d').clearRect(0, 0, 320, 240);
        cameraSource = '';
        draw();
        poll();
      };
    }
    if(acceptance){
      $('mission-title').textContent=acceptance.title;
      const stage=acceptance.kind==='manual'?'人工操作':acceptance.execution==='automatic'?'自动物理验收':'图形物理验收';
      $('mission-context').textContent=stage+(acceptance.seed==null?'':' · 种子 '+acceptance.seed);
      $('acceptance-purpose').textContent=acceptance.purpose;
      $('acceptance-criteria').textContent=acceptance.criteria;
      $('acceptance-context').hidden=false;
      $('dashboard').hidden=acceptance.telemetry===false;
      presentReport();
    }
    let busy = false;
    async function poll() {
      if (busy) return;
      busy = true;
      const selected = selector.value;
      const path = window.NAV_TEAM ? `/team-view.json?view=${encodeURIComponent(selected)}` : '/live.json';
      try {
        const response = await fetch(path, {cache:'no-store'});
        if (response.ok) {
          const data = await response.json();
          if(selected===selector.value){
            if(window.NAV_TEAM){
              if(data.frame && (!latest || data.version!==latest.displayVersion))
                accept({...data.frame,teamTargets:data.targets,displayVersion:data.version});
            } else if(!latest || data.frame!==latest.frame)accept(data);
          }
        }
        const status = await fetch('/report.json', {cache:'no-store'});
        if(!status.ok){
          if(report){report=null;presentReport();}
          return;
        }
        const verdict = await status.json();
        if(typeof verdict.passed==='boolean'){
          report=verdict;
          presentReport();
        }
      } catch (error) {
        // A world may still be loading; the next poll can read its first frame.
      } finally {
        busy = false;
      }
    }
    poll();
    setInterval(poll, 200);
  }
  window.navigationDebug={get latest(){return latest},get frozen(){return frozen},layers,draw};
  setInterval(connection,500);draw();
})();
