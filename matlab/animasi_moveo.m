function animasi_moveo(mode)
% ANIMASI_MOVEO  Animasi 3D kinematika Moveo 6-DOF: mengambil dan memindahkan kubus.
%   Jalankan:  cd matlab; animasi_moveo            tampilkan animasi
%              animasi_moveo('simpan')             simpan juga ke matlab/animasi_moveo.mp4
%   Pembukanya menggerakkan keenam joint satu per satu.
%   Kiri: bentuk robot dari mesh CAD. Kanan atas: kerangka dan frame DH. Kanan bawah: sudut joint.
%   Kinematika maju memakai tabel DH, kinematika balik memakai rumus analitik (pergelangan sferis).
%   Cukup MATLAB dasar, tanpa toolbox. Ini murni kinematika: gaya dan tabrakan dihitung di Gazebo dan MoveIt.
if nargin < 1, mode = ''; end
sini = fileparts(mfilename('fullpath'));
paket = fullfile(fileparts(sini), 'moveo_ros2_ws', 'src', 'moveo_description');
m = baca_joint(fullfile(paket, 'config', 'joints.yaml'));
DH = tabel_dh(m);
periksa(m, DH);

%% ------------------------------------------------------------------ gerakan
% Titik dalam frame base (permukaan papan, z = 0). Permukaan meja di z = -0,04 m.
ambil = [0; 0.388; -0.025];  taruh = [-0.120; 0.369; -0.025];   % pusat kubus
TCP = 0.119;  NAIK = [0;0;0.08];  JEPIT = acos(30/80);          % tool0 ke pusat kubus, tinggi angkat, sudut bukaan 30 mm
siaga = [0 30 60 0 60 0]'*pi/180;
q1 = balik(m, DH, pose_bawah(ambil+NAIK, TCP));  q2 = balik(m, DH, pose_bawah(taruh+NAIK, TCP));
lurus = @(a, b) @(s) balik(m, DH, pose_bawah(a + (b-a)*s, TCP));
sendi = @(a, b) @(s) a + (b-a)*s;
%       gerak lengan                 gripper awal, akhir   jumlah frame   keterangan
langkah = {sendi(siaga, q1),         0, 0,         30, 'Approach: menuju atas kubus'; ...
           lurus(ambil+NAIK, ambil), 0, 0,         18, 'Approach: turun lurus'; ...
           lurus(ambil, ambil),      0, JEPIT,     12, 'Grasp: menjepit'; ...
           lurus(ambil, ambil+NAIK), JEPIT, JEPIT, 18, 'Lift: mengangkat'; ...
           sendi(q1, q2),            JEPIT, JEPIT, 24, 'Transfer: memindahkan'; ...
           lurus(taruh+NAIK, taruh), JEPIT, JEPIT, 18, 'Place: turun lurus'; ...
           lurus(taruh, taruh),      JEPIT, 0,     12, 'Release: melepas'; ...
           lurus(taruh, taruh+NAIK), 0, 0,         18, 'Naik'; ...
           sendi(q2, siaga),         0, 0,         30, 'Kembali ke pose siaga'};
% Pembuka: tiap joint digerakkan bolak-balik sendirian dari pose siaga
ayun = [50 25 -40 80 -60 90]*pi/180;  arti = {'memutar lengan', 'mengayun lengan atas', 'menekuk siku', ...
        'memutar lengan bawah', 'menekuk pergelangan', 'memutar gripper'};
Q = [];  G = [];  K = [];  ket = {};
for j = 1:6
    for t = linspace(0, 1, 22)
        q = siaga;  q(j) = q(j) + ayun(j)*sin(pi*t)^2;
        Q(:,end+1) = q;  G(end+1) = 0;  K(end+1) = 0;  ket{end+1} = sprintf('J%d: %s', j, arti{j}); %#ok<AGROW>
    end
end
for k = 1:size(langkah,1)
    for t = linspace(0, 1, langkah{k,4})
        s = 10*t^3 - 15*t^4 + 6*t^5;                            % profil quintic: mulai dan berhenti halus
        Q(:,end+1) = langkah{k,1}(s);  G(end+1) = langkah{k,2} + (langkah{k,3}-langkah{k,2})*s;  K(end+1) = k;  ket{end+1} = langkah{k,5}; %#ok<AGROW>
    end
end
N = numel(G);
assert(all(max(abs(Q), [], 2) < m.up), 'gerakan melewati batas joint');
assert(max(max(abs(diff(Q, 1, 2)))) < 0.3, 'sudut joint melompat');

%% ------------------------------------------------------------------ gambar
f = figure('Color', 'w', 'Position', [60 60 1200 680], 'Name', 'Kinematika Moveo 6-DOF');
try, theme(f, 'light'); catch, end
ax = axes('Position', [-0.03 -0.04 0.66 1.02]);  hold on;
gelap = [.25 .27 .30];  terang = [.70 .72 .75];  biru = [.15 .55 .80];  motor = [.55 .47 .36];
%        nama            frame  warna
bagian = {'base_link',     0, terang;  'link_1',       1, gelap;  'link_2',       2, terang; 'link_3', 3, gelap; ...
          'link_4',        4, terang;  'link_5',       5, gelap;  'link_6',       6, motor;  'gripper_base', 7, gelap; ...
          'right_gear',    8, biru;    'right_pivot',  9, biru;   'right_finger', 10, terang; ...
          'left_gear',     11, biru;   'left_pivot',  12, biru;   'left_finger',  13, terang};
H = zeros(1, 14);
for k = 0:13, H(k+1) = hgtransform('Parent', ax); end
for k = 1:size(bagian,1)
    mesh3d(fullfile(paket, 'meshes', 'visual', [bagian{k,1} '.stl']), bagian{k,3}, H(bagian{k,2}+1));
    mesh3d(fullfile(paket, 'meshes', 'visual', [bagian{k,1} '_hardware.stl']), motor, H(bagian{k,2}+1));
end
kotak([0.6 0.4 0.04], [.76 .62 .46], hgtransform('Parent', ax, 'Matrix', geser([0;0.5;-0.06])));
kubus = hgtransform('Parent', ax);  kotak([.03 .03 .03], [.85 .2 .12], kubus);
jejak = plot3(NaN, NaN, NaN, '-', 'Color', [.96 .45 .19], 'LineWidth', 2);
axis equal;  axis([-0.32 0.42 -0.3 0.72 -0.09 0.62]);  axis off;  view(128, 22);
light('Position', [1 1.5 2], 'Style', 'infinite');  light('Position', [1 -1 0.6], 'Style', 'infinite', 'Color', [.35 .35 .35]);
judul = annotation('textbox', [0.02 0.91 0.56 0.07], 'String', ' ', 'EdgeColor', 'none', 'FontSize', 15, 'FontWeight', 'bold', 'Color', [.1 .1 .1]);

a2 = axes('Position', [0.63 0.50 0.35 0.43]);  hold on;
tulang = plot3(0, 0, 0, '-o', 'Color', [.15 .49 .88], 'LineWidth', 4, 'MarkerSize', 7, 'MarkerFaceColor', 'w');
F = zeros(1, 7);
for k = 1:7                                                     % frame DH 0..6: x merah, y hijau, z biru
    F(k) = hgtransform('Parent', a2);  w = eye(3);
    for j = 1:3, line([0 .07*w(1,j)], [0 .07*w(2,j)], [0 .07*w(3,j)], 'Color', w(j,:)*.85, 'LineWidth', 2, 'Parent', F(k)); end
end
axis equal;  axis([-0.3 0.4 -0.25 0.5 -0.05 0.6]);  view(128, 22);  grid on;
title('Kerangka dan frame DH (x merah, y hijau, z biru)', 'FontSize', 10);  xlabel('x [m]');  ylabel('y [m]');  zlabel('z [m]');

a3 = axes('Position', [0.66 0.13 0.31 0.27]);  hold on;
warna = [.15 .49 .88; .96 .45 .19; .17 .63 .35; .55 .35 .75; .80 .20 .30; .35 .35 .35];
garis = zeros(1, 6);
for j = 1:6, garis(j) = plot(1:N, Q(j,:)*180/pi, 'Color', warna(j,:), 'LineWidth', 1.5); end
batas = [floor(min(Q(:))*18/pi)*10 ceil(max(Q(:))*18/pi)*10];  xlim([1 N]);  ylim(batas);  grid on;
kini = plot([1 1], batas, 'k-');
legend(garis, {'J1','J2','J3','J4','J5','J6'}, 'Location', 'southoutside', 'Orientation', 'horizontal');
title('Sudut joint', 'FontSize', 10);  xlabel('Frame');  ylabel('Sudut [°]');

%% ------------------------------------------------------------------ jalankan
video = [];  folder = fullfile(tempdir, 'animasi_moveo');
if strcmp(mode, 'simpan')
    if exist('VideoWriter', 'class') || exist('VideoWriter', 'file')
        video = VideoWriter(fullfile(sini, 'animasi_moveo.mp4'), 'MPEG-4');  video.FrameRate = 20;  open(video);
    elseif ~exist(folder, 'dir'), mkdir(folder);                % Octave: simpan sebagai PNG berurutan
    end
end
P = NaN(3, N);  Tk = geser(ambil);
for i = 1:N
    if ~ishandle(f), return; end                                % jendela ditutup pengguna
    T = frame_link(m, Q(:,i), G(i));
    for k = 1:14, set(H(k), 'Matrix', T(:,:,k)); end
    [T6, A] = maju(DH, Q(:,i));
    if K(i) >= 4 && K(i) <= 6                                   % kubus ikut gripper sejak diangkat sampai diletakkan
        if K(i-1) == 3, bawa = T6 \ Tk; end
        Tk = T6 * bawa;
    end
    set(kubus, 'Matrix', Tk);
    P(:,i) = T6(1:3,4) + T6(1:3,3)*TCP;
    set(jejak, 'XData', P(1,1:i), 'YData', P(2,1:i), 'ZData', P(3,1:i));
    titik = [[0;0;0] squeeze(A(1:3,4,2:7)) P(:,i)];
    set(tulang, 'XData', titik(1,:), 'YData', titik(2,:), 'ZData', titik(3,:));
    for k = 1:7, set(F(k), 'Matrix', A(:,:,k)); end
    set(kini, 'XData', [i i]);
    set(judul, 'String', ket{i});
    drawnow;
    if ~isempty(video), writeVideo(video, getframe(f));
    elseif strcmp(mode, 'simpan'), g = getframe(f);  imwrite(g.cdata, fullfile(folder, sprintf('%04d.png', i)));
    else, pause(0.03);
    end
end
if ~isempty(video), close(video);  disp(['Tersimpan: ' fullfile(sini, 'animasi_moveo.mp4')]); end
fprintf('Kubus berakhir di (%.3f, %.3f) m, tujuan (%.3f, %.3f) m\n', Tk(1,4), Tk(2,4), taruh(1), taruh(2));
end

%% ================================================================== kinematika
function m = baca_joint(berkas)
j = fileread(berkas);
for i = 1:6
    b = regexp(j, sprintf('\njoint_%d: \\{([^}]*)\\}', i), 'tokens', 'once');  b = b{1};
    m.off(:,i) = daftar(b, 'xyz');  m.ax(:,i) = daftar(b, 'axis');
    v = regexp(b, 'upper:\s*([-\d.]+)', 'tokens', 'once');  m.up(i,1) = str2double(v{1});
end
b = regexp(j, '\ntool0: \{([^}]*)\}', 'tokens', 'once');  m.tool = daftar(b{1}, 'xyz');
end

function v = daftar(s, kunci)
v = regexp(s, [kunci ':\s*\[([^\]]*)\]'], 'tokens', 'once');  v = sscanf(strrep(v{1}, ',', ' '), '%f');
end

function DH = tabel_dh(m)                % DH standar: [selisih theta, d, a, alpha], theta = q + selisih
s = pi/2;
DH = [ 0  m.off(3,2)            0           -s;
      -s  0                     m.off(3,3)   0;
       s  0                     0            s;
       0  m.off(3,4)            0           -s;
       0  0                     0            s;
       0  m.off(3,6)+m.tool(3)  0            0];
end

function [T, A] = maju(DH, q)            % pose tool0, dan semua frame 0..6
T = eye(4);  A = zeros(4,4,7);  A(:,:,1) = T;
for i = 1:6
    c = cos(q(i)+DH(i,1));  s = sin(q(i)+DH(i,1));  ca = cos(DH(i,4));  sa = sin(DH(i,4));
    T = T*[c -s*ca s*sa DH(i,3)*c; s c*ca -c*sa DH(i,3)*s; 0 sa ca DH(i,2); 0 0 0 1];
    A(:,:,i+1) = T;
end
end

function q = balik(m, DH, T)             % siku ke atas, J5 positif
w = T(1:3,4) - DH(6,2)*T(1:3,3);         % wrist center
L1 = DH(1,2);  L2 = DH(2,3);  L3 = DH(4,2);
r = hypot(w(1), w(2));  s = w(3) - L1;  c3 = (r^2 + s^2 - L2^2 - L3^2)/(2*L2*L3);
assert(abs(c3) <= 1, 'target di luar jangkauan');
q = zeros(6,1);  q(1) = atan2(w(2), w(1));  q(3) = acos(c3);
q(2) = atan2(r, s) - atan2(L3*sin(q(3)), L2 + L3*cos(q(3)));
R = (putar([0;0;1], q(1))*putar([0;1;0], q(2)+q(3)))' * T(1:3,1:3);
q(5) = atan2(hypot(R(1,3), R(2,3)), R(3,3));
q(4) = atan2(R(2,3), R(1,3));  q(6) = atan2(R(3,2), -R(3,1));
assert(all(abs(q) < m.up), 'target melewati batas joint');
end

function periksa(m, DH)                  % tabel DH terhadap joints.yaml, lalu balik terhadap maju
rand('twister', 1);
for k = 1:200
    q = m.up .* (2*rand(6,1)-1);  T = frame_link(m, q, 0);
    assert(norm(maju(DH, q) - T(:,:,8)) < 1e-12, 'tabel DH tidak cocok dengan joints.yaml');
    q(2) = abs(q(2));  q(3) = abs(q(3));  q(5) = abs(q(5));     % cabang yang dipakai balik()
    if q(3) > 0.05 && q(5) > 0.05
        assert(norm(balik(m, DH, maju(DH, q)) - q) < 1e-9, 'kinematika balik salah');
    end
end
disp('Pemeriksaan lulus: tabel DH cocok dengan model URDF, kinematika balik cocok dengan kinematika maju');
fprintf('\nTabel DH standar\n  i   theta [°]      d [mm]    a [mm]   alpha [°]\n');
for i = 1:6, fprintf('  %d   q%d %+4.0f     %7.2f   %7.2f    %+4.0f\n', i, i, DH(i,1)*180/pi, 1000*DH(i,2), 1000*DH(i,3), DH(i,4)*180/pi); end
fprintf('\n');
end

function T = frame_link(m, q, g)         % frame mesh: base, link 1-6, gripper_base, lalu enam bagian gripper
T = repmat(eye(4), [1 1 14]);
for i = 1:6, T(:,:,i+1) = T(:,:,i)*gerak(m.off(:,i), m.ax(:,i), q(i)); end
T(:,:,8) = T(:,:,7)*geser(m.tool);
for s = [-1 1]                           % kanan, kiri. Letak poros dari gripper.xacro
    k = 9 + 3*(s > 0);
    T(:,:,k)   = T(:,:,8)*gerak([0; s*.014; .024], [s;0;0], g);
    T(:,:,k+1) = T(:,:,8)*gerak([0; s*.007; .044], [s;0;0], g);
    T(:,:,k+2) = T(:,:,k)*gerak([0; s*.040; 0], [-s;0;0], g);
end
end

function T = gerak(p, sumbu, q)
T = geser(p);  T(1:3,1:3) = putar(sumbu, q);
end

function T = geser(p)
T = eye(4);  T(1:3,4) = p;
end

function R = putar(n, q)                 % rumus Rodrigues
S = [0 -n(3) n(2); n(3) 0 -n(1); -n(2) n(1) 0];  R = eye(3) + sin(q)*S + (1-cos(q))*S*S;
end

function T = pose_bawah(p, tcp)          % gripper tegak ke bawah, pusat jepitan di p
T = geser(p + [0;0;tcp]);  T(1:3,1:3) = putar([0;0;1], atan2(p(2), p(1)))*putar([0;1;0], pi);
end

%% ================================================================== mesh
function mesh3d(berkas, warna, induk)    % STL biner, titik dirapatkan ke kisi 2,5 mm agar animasi ringan
id = fopen(berkas, 'r', 'ieee-le');
if id < 0, return; end                   % tidak semua link punya kedua mesh
fseek(id, 80, 'bof');  n = fread(id, 1, 'uint32');
d = fread(id, [12 n], '12*float32=>double', 2);  fclose(id);
V = reshape(d(4:12,:), 3, [])';
[~, ia, ic] = unique(round(V/0.0025), 'rows');  V = V(ia,:);  S = reshape(ic, 3, [])';
S = S(S(:,1) ~= S(:,2) & S(:,2) ~= S(:,3) & S(:,1) ~= S(:,3), :);
[~, ia] = unique(sort(S, 2), 'rows');
tampil(V, S(ia,:), warna, induk);
end

function kotak(u, warna, induk)
V = [0 0 0; 1 0 0; 1 1 0; 0 1 0; 0 0 1; 1 0 1; 1 1 1; 0 1 1] - 0.5;
tampil(V.*repmat(u, 8, 1), [1 4 3 2; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8], warna, induk);
end

function tampil(V, S, warna, induk)
patch('Vertices', V, 'Faces', S, 'FaceColor', warna, 'EdgeColor', 'none', 'FaceLighting', 'flat', ...
      'AmbientStrength', 0.45, 'DiffuseStrength', 0.7, 'SpecularStrength', 0.1, 'Parent', induk);
end
