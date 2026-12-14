function X=read_log_v2(out,name,nc,t)
v=out.get(name);assert(isa(v,'timeseries'),'Expected Timeseries %s',name);
a=squeeze(v.Data);if size(a,1)~=numel(v.Time),a=a.';end
a=reshape(a,numel(v.Time),nc);[tt,ii]=unique(v.Time,'last');X=interp1(tt,a(ii,:),t,'previous','extrap');
end
