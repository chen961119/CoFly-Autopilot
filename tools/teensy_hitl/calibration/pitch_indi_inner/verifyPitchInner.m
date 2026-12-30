function verifyPitchInner(base)
% Compare every exported data line and its native time axis to the archived CSVs.
if nargin==0,base=pwd;end
tab=readcell(fullfile(base,'tables','conditions.csv'),'Delimiter',',','Encoding','UTF-8');
count=0;
for i=1:size(tab,1)-1
    id=sprintf('%02d',i);
    folder=fileparts(fullfile(base,tab{i+1,end}));
    tr=readmatrix(fullfile(folder,'tracking.csv'),'NumHeaderLines',1);
    raw=readmatrix(fullfile(folder,'response.csv'),'NumHeaderLines',1);
    surf=readmatrix(fullfile(folder,'elevator.csv'),'NumHeaderLines',1);
    t=raw(:,1);tt=tr(:,1);
    da=readmatrix(fullfile(folder,'aileron.csv'),'NumHeaderLines',1);
    segments=readmatrix(fullfile(folder,'segments.csv'),'NumHeaderLines',1);
    ref={[tt,tr(:,3)],[tt,tr(:,2)],[tt,tr(:,4)],[t,raw(:,13)],[t,raw(:,14)]};
    for k=2:7,ref{end+1}=[t,da(:,k)];end %#ok<AGROW>
    for k=2:5,ref{end+1}=[tt,segments(:,k)];end %#ok<AGROW>
    for k=8:10,ref{end+1}=[t,surf(:,k)];end %#ok<AGROW>
    for k=2:10,ref{end+1}=[t,raw(:,k)];end %#ok<AGROW>
    for k=2:4,ref{end+1}=[t,surf(:,k)];end %#ok<AGROW>
    in=readmatrix(fullfile(folder,'schedule.csv'),'NumHeaderLines',1);
    for k=[29:34 8:16 26:28],ref{end+1}=[t,in(:,k)];end %#ok<AGROW>
    h=openfig(fullfile(base,'original',[id '.fig']),'invisible');
    clean=onCleanup(@() close(h));
    axesFound=findall(h,'Type','axes');
    assert(numel(axesFound)==16)
    for ax=axesFound(:)'
        for line=findall(ax,'Type','line')'
            v=[line.XData(:),line.YData(:)];
            match=find(cellfun(@(x) isequal(x,v),ref),1);
            if isempty(match), disp(ax.Title.String);disp([size(v,1),v(1,2),v(end,2)]); end; assert(~isempty(match),id);
            ref(match)=[];count=count+1;
        end
    end
    assert(isempty(ref));
    clear clean
end
fprintf('Reopened %d figures and verified %d exact CSV/FIG curves\n',size(tab,1)-1,count)
end
