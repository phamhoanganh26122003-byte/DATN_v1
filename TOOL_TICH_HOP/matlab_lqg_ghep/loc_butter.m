function y = loc_butter(x, f, kieu, fs)
%LOC_BUTTER  Butterworth bac 4 loc hai chieu (filtfilt), dung voi scipy butter + sosfiltfilt.
%   kieu = 'high' (f = tan so cat, Hz) hoac 'bandpass' (f = [f1 f2]). Can Signal Processing Toolbox
%   (Octave: pkg load signal). Dung dang [b,a] cho ca MATLAB va Octave.
if strcmp(kieu, 'bandpass')
    [b, a] = butter(4, f / (fs / 2));
else
    [b, a] = butter(4, f / (fs / 2), 'high');
end
y = filtfilt(b, a, x);
end
