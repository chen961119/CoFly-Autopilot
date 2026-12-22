function checkEndpoints(mdl)
sub=[mdl '/UDP_transaction_at_2ms/'];
n=coflyAircraftCount();
assert(numel(find_system([mdl '/UDP_transaction_at_2ms'],'SearchDepth',1,'RegExp','on','Name','^UDP Send [A-G] loopback$'))==n)
for i=1:n+1
    if i==1
        blk=[sub 'UDP Receive'];
    else
        blk=sprintf('%sUDP Send %c loopback/UDP Send',sub,63+i);
        assert(strcmp(get_param(blk,'remoteURL'),sprintf('''127.0.0.%d''',i)))
    end
    assert(strcmp(get_param(blk,'localURL'),'''127.0.0.1''') && ...
        strcmp(get_param(blk,'localPort'),'24550') && strcmp(get_param(blk,'remotePort'),'24551'));
end
end
