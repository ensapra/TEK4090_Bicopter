function text = number_text(format,x)
% Number for the paper, or "none" when there is no such value.
text = 'none';
if isfinite(x)
    text = sprintf(format,x);
end
end
