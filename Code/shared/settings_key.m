function key = settings_key(c)
% Short fingerprint of the settings that can change a result.
c = rmfield(c,{'output','hardware'});
c.sim = rmfield(c.sim,{'method','frequency','timeout','originalTimeout'});
key = 5381;
for b = double(unicode2native(jsonencode(orderfields(c)),'UTF-8')), key = mod(33*key+b,2^32); end
key = sprintf('%010.0f',key);
end
