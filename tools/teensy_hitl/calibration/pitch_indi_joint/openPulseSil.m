function openPulseSil()
% Matched pair of free responses, isolated MEX. No controllers in the loop.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
out=fullfile(root,'runs','pitch_indi_joint_work','torsion');
old=path;clean=onCleanup(@()path(old));addpath(fullfile(root,'scripts'),out);
job=buildFlexible();obj=cell(1,numel(job.sources));
for j=1:numel(obj)
    [~,stem]=fileparts(job.sources(j).name);
    hits=dir(fullfile(out,[stem '.o*']));assert(isscalar(hits));obj{j}=fullfile(out,hits.name);
end
clear torsion_replay_mex
mex('-silent',job.args{:},'-outdir',out,'-output','torsion_replay_mex',job.targets{1},obj{:});
for gj=[35,70,140]
    ini=fullfile(out,sprintf('case3_GJ%d.bin',gj));
    u=zeros(12,600);u(10:12,:)=.17;
    [y0,~,~]=torsion_replay_mex(ini,u);
    u(7:9,101:110)=repmat(deg2rad([1;-.5;-.5]),1,10);
    [y,~,~]=torsion_replay_mex(ini,u);
    assert(all(isfinite([y;y0]),'all'));
    t=(0:600)'*.002;ind=[5 12 19];
    q=y(ind,:)';ref=y0(ind,:)';dq=q-ref;v=y([7 14 21],:)';vb=y0([7 14 21],:)';
    writetable(table(t,q,ref,dq,v,vb),fullfile(out,sprintf('pulse%d.csv',gj)));
    fprintf('GJ %d, observed speeds %.6f to %.6f m/s, peak rate difference %.4f deg/s.\n',gj,min([v;vb],[],'all'),max([v;vb],[],'all'),max(abs(dq),[],'all'));
end
clear torsion_replay_mex
end
