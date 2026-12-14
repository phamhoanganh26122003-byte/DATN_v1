function [w,q]=encoder_v2(qm,nw,nq,delta,phase,Ts)
%#codegen
persistent previous zero
n=floor(qm(:)./delta(:)+phase(:));
if isempty(previous),previous=n;zero=n;end
q=(n-zero).*delta(:)+nq(:);w=(n-previous).*delta(:)/Ts+nw(:);previous=n;
end
