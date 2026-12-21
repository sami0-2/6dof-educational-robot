function frames_to_mp4(frameDir, names, outDir)
%FRAMES_TO_MP4  Join the JPEG frames of js/recorder.js into MP4 videos (H.264, 30 fps).
%   frames_to_mp4(frameDir, names, outDir) reads frameDir/<name>/f*.jpg for
%   every name in the cell array names and writes outDir/<name>.mp4.
%
%   Example (from web_sim/tools):
%     frames_to_mp4('C:\temp\frames', {'web_pick_place_ctc'}, '..\..\..\05_Media\videos')
%
%   See also VIDEOWRITER, RECORD_VIDEOS.

for i = 1:numel(names)
    f = dir(fullfile(frameDir, names{i}, 'f*.jpg'));
    if isempty(f), error('frames_to_mp4:noFrames', 'No frames in %s', fullfile(frameDir, names{i})); end
    file = fullfile(outDir, [names{i} '.mp4']);
    v = VideoWriter(file, 'MPEG-4');
    v.FrameRate = 30;
    v.Quality = 90;
    open(v);
    for k = 1:numel(f)
        writeVideo(v, imread(fullfile(f(k).folder, f(k).name)));
    end
    close(v);
    d = dir(file);
    fprintf('%s: %d frames, %.1f s, %.1f MB\n', names{i}, numel(f), numel(f) / v.FrameRate, d.bytes / 1e6);
end
end
