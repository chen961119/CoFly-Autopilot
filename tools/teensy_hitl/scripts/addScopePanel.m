function addScopePanel(m,x,y,pitch,name,caption,tags,widths,indices,titles,units)
a=Simulink.Annotation(m,caption);a.Position=[x y];a.FontSize=10;a.FontWeight='bold';
n=numel(tags);
blk=[m '/' name];
add_block('simulink/Sinks/Scope',blk,'NumInputPorts',num2str(n),...
    'OpenAtSimulationStart','off','Position',[x+263 y+26 x+376 y+26+n*pitch]);
sc=get_param(blk,'ScopeConfiguration');
sc.LayoutDimensions=[n 1];sc.AxesScaling='Auto';sc.Position=[90 70 1050 790];
sc.DisplayFullPath=false;
ph=get_param(blk,'PortHandles');
for j=1:n
    sc.ActiveDisplay=j;sc.Title=titles{j};sc.YLabel=units{j};sc.ShowGrid=true;sc.ShowLegend=true;
    pos=get_param(ph.Inport(j),'Position');
    src=selectSignal(m,x,pos(2),tags{j},widths(j),indices{j},sprintf('%s_%d',name,j));
    line=add_line(m,src,sprintf('%s/%d',name,j),'autorouting','on');
    set_param(line,'Name',strtok(titles{j}))
end
end

function src=selectSignal(m,x,y,t,width,idx,name)
f=['From_' name];
add_block('built-in/From',[m '/' f],'GotoTag',t,'ShowName','off','Position',[x y-10 x+72 y+10]);
src=[f '/1'];
if ~isequal(idx,1:width)
    s=['Select_' name];
    add_block('simulink/Signal Routing/Selector',[m '/' s],...
        'NumberOfDimensions','1','IndexOptionArray',{'Index vector (dialog)'},...
        'IndexParamArray',{mat2str(idx)},'InputPortWidth',num2str(width),...
        'ShowName','off','Position',[x+100 y-12 x+146 y+12]);
    add_line(m,src,[s '/1']);src=[s '/1'];
end
end
