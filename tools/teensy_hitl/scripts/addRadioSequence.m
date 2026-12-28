function addRadioSequence(m,name,pos)
% Manual Switch is a run-time control. The script clock starts on the ON edge.
x=pos(1); y=round(mean(pos([2 4])));
add_block('built-in/S-Function',[m '/' name],'FunctionName','cofly_sequence_sfun',...
    'Parameters','CL_RT_Sequence, CL_RT_Trigger','Position',pos,...
    'Mask','on','MaskDisplay','disp(''8 ch RC'')');
add_block('simulink/Signal Routing/Manual Switch',[m '/Trigger'],...
    'sw','0','Position',[x-68 y-20 x-38 y+20]);
for k=1:2
    names={'ON','OFF'}; label=names{k};
    cy=y+(2*k-3)*21;
    add_block('built-in/Constant',[m '/' label],'Value',num2str(2-k),...
        'Position',[x-134 cy-10 x-104 cy+10],'ShowName','off');
    add_line(m,[label '/1'],sprintf('Trigger/%d',k),'autorouting','on');
end
add_line(m,'Trigger/1',[name '/1'],'autorouting','on');
end
