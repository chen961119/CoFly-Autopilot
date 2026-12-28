function config=coflyReceiverConfig(params,rate)
% 脚本和摇杆共用接收机标定。按 CH1～8 排列，每通道五个参数。
validateattributes(rate,{'double'},{'scalar','real','finite','>',4,'<=',500})
channels=repmat([1000;1500;2000;1;10],1,8);
if isfield(params,'A')
    for k=1:8
        prefix=sprintf('RC%d_',k);
        p=params.A;
        channels(:,k)=[p.([prefix 'MIN']); p.([prefix 'TRIM']); p.([prefix 'MAX']); ...
                       p.([prefix 'REV']); p.([prefix 'DZ'])];
    end
end
config=[rate channels(:).'];
end
