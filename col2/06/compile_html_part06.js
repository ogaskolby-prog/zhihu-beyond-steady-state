const fs = require('fs'),cp = require('child_process');
process.chdir(__dirname);
const css=fs.readFileSync('article.css','utf8');
for (const name of ['tl431_opto_loop_part06','model_and_verification_notes','REVIEW','bilibili_video_script_part06']) {
 const md=fs.readFileSync(name+'.md','utf8');
 const title=md.split('\n')[0].slice(2).trim();
 const body=cp.execFileSync('pandoc',['-f','markdown+tex_math_dollars-smart','-t','html5','--mathml','--wrap=none'],{input:md,encoding:'utf8'})
 .replace(/<img src="(figures\/[a-zA-Z0-9_]+\.png)"/g,(_,p)=>'<img src="data:image/png;base64,'+fs.readFileSync(p).toString('base64')+'"')
 .replace(/<table/g,'<div class="sc"><table').replace(/<\/table>/g,'</table></div>');
 const html='<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>'+title+'</title><style>'+css+'</style></head><body><main><article>'+body+'</article></main>'+ `
<dialog><button type="button">关闭</button><img alt="放大图"></dialog>
<script>
const d=document.querySelector('dialog'),large=d.querySelector('img');
document.querySelectorAll('figure img').forEach(im=>{im.tabIndex=0; im.title='点击放大'; im.onclick=()=>{large.src=im.src;large.alt=im.alt;d.showModal();d.scrollTop=0;d.scrollLeft=0};im.onkeydown=e=>{if(e.key==='Enter')im.click()}});
d.onclick=()=>d.close();
</script></body></html>`;
 fs.writeFileSync(name+(name.startsWith('tl431')?'_readable':'')+'.html',html)
}
