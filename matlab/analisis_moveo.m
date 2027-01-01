function hasil = analisis_moveo()
% ANALISIS_MOVEO  Kinematika, torsi, percepatan, dan gripper Moveo 6-DOF, beserta grafiknya.
%   Jalankan:  cd matlab; hasil = analisis_moveo();
%   Cukup MATLAB dasar (tanpa toolbox) atau GNU Octave. Grafik disimpan ke docs/img/matlab.
%   Data dibaca dari joints.yaml dan inertials.yaml yang juga dipakai URDF, jadi tidak ada angka ganda.
%   Hitungan diperiksa dengan assert. Beda dengan rekaman Gazebo hanya menghasilkan peringatan.

akar = fileparts(fileparts(mfilename('fullpath')));
gbr = fullfile(akar, 'docs', 'img', 'matlab');
if ~exist(gbr, 'dir'), mkdir(gbr); end
m = baca_model(fullfile(akar, 'moveo_ros2_ws', 'src', 'moveo_description', 'config'));
JARI = 0.1326;      % wrist center ke ujung jari, gripper terbuka [CAD]
nol = zeros(6,1);  siaga = [0 0.5236 1.0472 0 1.0472 0]';
rand('twister', 1);  % hasil acak dapat diulang

%% ------------------------------------------------------------------ pemeriksaan model
[p, R] = fk(m, nol);
assert(norm(p(:,6) + R(:,:,6)*[0;0;0.045] - [0;0;0.76162]) < 1e-9, 'FK pose nol salah');
for k = 1:20
    q = acak(m);  v = 2*rand(6,1)-1;  a = 2*rand(6,1)-1;  h = 1e-5;
    g = rnea(m, q, nol, nol, 9.81);
    M = inersia(m, q);
    assert(norm(M - M') < 1e-9 && min(eig((M+M')/2)) > 0, 'matriks inersia tidak valid');
    for i = 1:6      % torsi gravitasi = turunan energi potensial
        e = nol;  e(i) = h;
        assert(abs((potensial(m,q+e) - potensial(m,q-e))/(2*h) - g(i)) < 1e-6, 'gravitasi salah');
    end
    % daya aktuator = laju energi total (menguji suku Coriolis)
    E = @(t) energi(m, q + v*t + a*t^2/2, v + a*t);
    assert(abs((E(h)-E(-h))/(2*h) - v'*rnea(m,q,v,a,9.81)) < 1e-6, 'keseimbangan daya salah');
    % determinan Jacobian wrist center terhadap rumus analitis
    r = p_wrist(m, q);
    analitis = m.L(2)*m.L(3)*abs(sin(q(3))*sin(q(5)))*hypot(r(1), r(2));
    assert(abs(abs(det(jacobian(m,q))) - analitis) < 1e-9, 'Jacobian salah');
end
disp('Pemeriksaan model lulus: FK, gravitasi, Coriolis, inersia, Jacobian');

%% ------------------------------------------------------------------ 1. pose
f = gambar(900, 420);
pose = {nol, 'Pose nol (tegak)'; siaga, 'Pose siaga: J2 30°, J3 60°, J5 60°'};
for k = 1:2
    subplot(1,2,k);  hold on;
    [p, R] = fk(m, pose{k,1});  tip = p(:,5) + R(:,:,6)*[0;0;JARI];
    x = [0 p(1,2) p(1,3) p(1,5) tip(1)];  z = [0 p(3,2) p(3,3) p(3,5) tip(3)];
    fill([-0.195 0.355 0.355 -0.195], [-0.016 -0.016 0 0], [.85 .85 .85], 'EdgeColor', 'none');
    plot(x, z, '-', 'Color', w(1), 'LineWidth', 4);
    plot(x(2:4), z(2:4), 'o', 'MarkerSize', 9, 'MarkerFaceColor', 'w', 'Color', tinta(), 'LineWidth', 1.5);
    nama = {'J1','J2','J3','J4/J5 (wrist center)','Ujung jari'};
    for i = 2:5, text(x(i)+0.03, z(i)+0.035, nama{i}); end
    axis equal;  axis([-0.25 0.65 -0.08 0.88]);  rapi(pose{k,2}, 'x [m]', 'z dari papan [m]');
end
simpan(f, gbr, '01_pose');

%% ------------------------------------------------------------------ 2. ruang kerja
[a2, a3, a5] = ndgrid(linspace(-m.up(2),m.up(2),120), linspace(-m.up(3),m.up(3),110), linspace(-m.up(5),m.up(5),25));
xw = m.L(2)*sin(a2) + m.L(3)*sin(a2+a3);  zw = m.L(1) + m.L(2)*cos(a2) + m.L(3)*cos(a2+a3);
xt = xw + JARI*sin(a2+a3+a5);             zt = zw + JARI*cos(a2+a3+a5);
aman = zt > 0 & zw > 0.045;     % di atas papan; 45 mm = setengah lebar pergelangan
f = gambar(720, 560);  hold on;
[xs, zs] = raster(xt(aman), zt(aman), 0.01);
h1 = plot(xs, zs, 's', 'MarkerSize', 4, 'Color', hexa('b6d5f8'), 'MarkerFaceColor', hexa('b6d5f8'));
[xs, zs] = raster(xw(aman), zw(aman), 0.01);
h2 = plot(xs, zs, 's', 'MarkerSize', 4, 'Color', hexa('519ced'), 'MarkerFaceColor', hexa('519ced'));
[p, R] = fk(m, siaga);  tip = p(:,5) + R(:,:,6)*[0;0;JARI];
h3 = plot([0 p(1,2) p(1,3) p(1,5) tip(1)], [0 p(3,2) p(3,3) p(3,5) tip(3)], 'o-', 'Color', w(2), 'LineWidth', 3, 'MarkerFaceColor', 'w');
plot([-0.195 0.355], [0 0], '-', 'Color', tinta(), 'LineWidth', 3);
legend([h1 h2 h3], {'Ujung jari', 'Wrist center', 'Lengan, pose siaga'}, 'Location', 'northeastoutside');
axis equal;  axis([-0.65 0.65 -0.05 0.9]);
hasil.jangkauan = max(xt(aman));
rapi(sprintf('Ruang kerja bidang samping: jangkauan ujung jari %.0f mm', 1000*hasil.jangkauan), 'x [m]', 'z dari papan [m]');
simpan(f, gbr, '02_ruang_kerja');

%% ------------------------------------------------------------------ 3-4. torsi gravitasi dan payload
beban = [0 0.1 0.2];
T = zeros(6, 3);
for b = 1:3
    mb = payload(m, beban(b));
    for j = 2:6, T(j,b) = gravitasi_maks(mb, j); end
end
hasil.gravitasi = T;
persen = 100 * T ./ repmat(m.eff, 1, 3);
persen4 = 100 * T(4,:) / m.eff4asli;
f = gambar(860, 440);  hold on;
warna = {hexa('84b9f3'), hexa('257de0'), hexa('0e3d7e')};
P = [persen(2:6,:); persen4];
batang(P, warna, '%.0f');
garis(100, 'Batas torsi tahan');
garis(50, 'Target desain');
set(gca, 'XTick', 1:6, 'XTickLabel', {'J2','J3','J4 gearbox','J5','J6','J4 motor asli'});
rapi('Torsi gravitasi terburuk terhadap torsi tahan motor', '', '% torsi tahan');  ylim([0 270]);
legenda(warna, {'Tanpa beban', '100 g', '200 g'}, 'northwest');
simpan(f, gbr, '03_torsi_gravitasi');

% payload terbesar supaya beban statis tetap 50% torsi tahan
lengan = (T(:,2) - T(:,1)) / beban(2);           % N·m per kg
hasil.payload = (0.5*m.eff - T(:,1)) ./ lengan;
hasil.payload(lengan < 1e-3) = Inf;              % J1 dan J6 tidak menahan beban ini
f = gambar(720, 380);  hold on;
batang(1000*hasil.payload(2:5), {w(1)}, '%.0f g');
set(gca, 'XTick', 1:4, 'XTickLabel', {'J2','J3','J4 gearbox','J5'});
[terkecil, i] = min(hasil.payload(2:5));
rapi(sprintf('Payload dibatasi J%d: sekitar %.0f g pada 50%% torsi tahan', i+1, 1000*terkecil), '', 'Payload [g]');
simpan(f, gbr, '04_payload');

%% ------------------------------------------------------------------ 5. peta torsi J2 dan J3
n = 45;  s2 = linspace(-m.up(2), m.up(2), n);  s3 = linspace(-m.up(3), m.up(3), n);
G2 = zeros(n);  G3 = zeros(n);
for i = 1:n
    for j = 1:n
        g = rnea(m, [0 s2(i) s3(j) 0 0 0]', nol, nol, 9.81);  G2(j,i) = abs(g(2));  G3(j,i) = abs(g(3));
    end
end
f = gambar(960, 420);
subplot(1,2,1);  peta(s2, s3, G2, 'Torsi gravitasi |J2| [N·m]', 'J2 [°]', 'J3 [°]');
subplot(1,2,2);  peta(s2, s3, G3, 'Torsi gravitasi |J3| [N·m]', 'J2 [°]', 'J3 [°]');
simpan(f, gbr, '05_peta_torsi');

%% ------------------------------------------------------------------ 6. singularitas
s5 = linspace(-m.up(5), m.up(5), n);  D = zeros(n);
for i = 1:n
    for j = 1:n, D(j,i) = abs(det(jacobian(m, [0 0.5236 s3(i) 0 s5(j) 0]'))); end
end
f = gambar(640, 480);
peta(s3, s5, 1000*D, 'Manipulabilitas |det J| × 10^{-3}, J2 = 30°', 'J3 [°]', 'J5 [°]');
simpan(f, gbr, '06_singularitas');

%% ------------------------------------------------------------------ 7. J4 motor asli mogok
s4 = linspace(0, 2.6, 200);  g4 = zeros(size(s4));
for i = 1:numel(s4)
    g = rnea(m, [0.7 -0.76 -0.81 s4(i) -1.19 2.47]', nol, nol, 9.81);  g4(i) = abs(g(4));
end
sisa = m.eff4asli - m.fric(4);
hasil.mogok_J4 = s4(find(g4 > sisa, 1));
f = gambar(760, 420);  hold on;
plot(s4, g4, '-', 'Color', w(1), 'LineWidth', 3);
garis(m.eff4asli, 'Torsi motor asli');
garis(sisa, 'Torsi motor dikurangi gesekan [EST]');
plot(1.199, interp1(s4, g4, 1.199), 'o', 'MarkerSize', 10, 'Color', w(2), 'MarkerFaceColor', w(2));
text(1.24, 0.150, 'Mogok di Gazebo: 1,199 rad');
text(0.12, 0.075, 'Torsi gravitasi J4');
xlim([0 2.6]);  ylim([0 0.25]);
rapi(sprintf('J4 tanpa gearbox: hitungan mogok di %.2f rad', hasil.mogok_J4), 'Sudut J4 [rad]', 'Torsi [N·m]');
simpan(f, gbr, '07_j4_mogok');
if abs(hasil.mogok_J4 - 1.199) > 0.03, warning('Mogok J4 berbeda dari rekaman Gazebo PHASE 03. Wajar bila data robot sudah diubah.'); end

%% ------------------------------------------------------------------ 8. batas percepatan
% Syarat konservatif: semua joint dipercepat bersamaan dengan tanda terburuk, memakai 80% torsi.
N = 400;  A1 = inf(6,1);  Ms = cell(N,1);  C = zeros(6,N);
for k = 1:N
    q = acak(m);  Ms{k} = inersia(m, q);
    C(:,k) = 0.8*m.eff - abs(rnea(m,q,nol,nol,9.81)) - m.fric - m.damp.*m.vel;
    A1 = min(A1, C(:,k) ./ diag(Ms{k}));
end
dasar = min(A1, 10);  skala = 1;     % 10 rad/s2 sudah cukup cepat untuk lengan ini
for k = 1:N, skala = min(skala, min(C(:,k) ./ (abs(Ms{k})*dasar))); end
hasil.batas_percepatan = floor(10*skala*dasar)/10;
puncak = 0;                          % uji ulang lengkap dengan Coriolis, dengan sampel lain
for k = 1:2000
    v = m.vel .* (2*rand(6,1)-1);  a = hasil.batas_percepatan .* sign(rand(6,1)-0.5);
    t = rnea(m, acak(m), v, a, 9.81) + m.damp.*v + m.fric.*sign(v);
    puncak = max(puncak, max(abs(t) ./ m.eff));
end
hasil.puncak_torsi = puncak;
assert(puncak < 1, 'batas percepatan melebihi torsi motor');
f = gambar(760, 500);  hold on;
batang([min(A1,60) hasil.batas_percepatan], {hexa('84b9f3'), hexa('0e3d7e')}, '%.1f');
set(gca, 'XTick', 1:6, 'XTickLabel', {'J1','J2','J3','J4','J5','J6'});  ylim([0 72]);
rapi(sprintf('Batas percepatan: torsi puncak %.0f%% pada 2000 kondisi acak', 100*puncak), '', 'Percepatan [rad/s^2]');
legenda({hexa('84b9f3'), hexa('0e3d7e')}, {'Mampu bila sendirian (dipotong di 60)', 'Usulan, semua joint bersamaan'}, 'northoutside');
simpan(f, gbr, '08_percepatan');

%% ------------------------------------------------------------------ 9. torsi sepanjang gerak
awal = [-1.2 -0.9 -0.6 -1.5 0.8 -1]';  akhir = [1.2 1.0 0.9 1.5 -0.8 1]';  d = akhir - awal;
% profil quintic: vmaks = 1.875 d/T, amaks = 5.7735 d/T^2
Tg = max([1.875*abs(d)./(0.9*m.vel); sqrt(5.7735*abs(d)./hasil.batas_percepatan)]);
t = linspace(0, Tg, 200);  u = t/Tg;  tau = zeros(6,200);
S = 10*u.^3-15*u.^4+6*u.^5;  V = (30*u.^2-60*u.^3+30*u.^4)/Tg;  A = (60*u-180*u.^2+120*u.^3)/Tg^2;
for k = 1:200
    v = d*V(k);  tau(:,k) = rnea(m, awal+d*S(k), v, d*A(k), 9.81) + m.damp.*v + m.fric.*sign(v);
end
f = gambar(960, 520);
for j = 1:6
    subplot(2,3,j);  hold on;
    plot([0 Tg], [0 0], '-', 'Color', [.8 .8 .8]);
    plot(t, 100*tau(j,:)/m.eff(j), '-', 'Color', w(1), 'LineWidth', 3);
    xlim([0 Tg]);  ylim([-60 60]);
    if j > 3, sx = 'Waktu [s]'; else, sx = ''; end
    rapi(sprintf('J%d: puncak %.0f%%', j, 100*max(abs(tau(j,:)))/m.eff(j)), sx, '% torsi motor');
end
simpan(f, gbr, '09_torsi_gerak');
hasil.durasi = Tg;

%% ------------------------------------------------------------------ 10. gripper
qg = linspace(0.15, 1.53, 200);  buka = 80*cos(qg);
gaya = m.effg ./ (2*0.04*sin(qg));     % kerja virtual, satu servo menggerakkan dua jari
qk = acos(30/80);  hasil.jepit_kubus = m.effg / (2*0.04*sin(qk));
f = gambar(900, 400);
subplot(1,2,1);  hold on;  plot([0 qg], [80 buka], '-', 'Color', w(1), 'LineWidth', 3);
plot(qk, 30, 'o', 'MarkerSize', 9, 'Color', w(2), 'MarkerFaceColor', w(2));
text(qk-0.95, 24, sprintf('Kubus 30 mm: %.2f rad', qk));
xlim([0 1.6]);  rapi('Bukaan gripper', 'Sudut gripper [rad]', 'Bukaan [mm]');
subplot(1,2,2);  hold on;  plot(buka, gaya, '-', 'Color', w(1), 'LineWidth', 3);
plot(30, hasil.jepit_kubus, 'o', 'MarkerSize', 9, 'Color', w(2), 'MarkerFaceColor', w(2));
text(6, hasil.jepit_kubus+8, sprintf('Kubus 30 mm: %.0f N per jari', hasil.jepit_kubus));
xlim([0 80]);  ylim([0 110]);  rapi('Gaya jepit ideal pada torsi stall', 'Bukaan [mm]', 'Gaya per jari [N]');
simpan(f, gbr, '10_gripper');

%% ------------------------------------------------------------------ 11. model terhadap Gazebo
% Effort dari Gazebo ternyata hanya gravitasi + Coriolis. Percepatan, gesekan, dan redaman tidak ikut,
% jadi model di sini juga dihitung tanpa ketiganya.
g = dlmread(fullfile(akar, 'matlab', 'gerak_gazebo.csv'), ',');   % dari moveo_gazebo/test/record_motion.py
t = g(:,1);  Q = g(:,2:7)';  V = g(:,8:13)';  ukur = g(:,14:19)';  model = zeros(size(ukur));
for k = 2:numel(t)-1
    model(:,k) = rnea(m, Q(:,k), V(:,k), nol, 9.81);
end
% Median, karena effort Gazebo kadang melonjak satu sampel akibat siklus controller yang tidak rata
hasil.selisih_gazebo = median(abs(model(:,2:end-1) - ukur(:,2:end-1)), 2) ./ m.eff;
f = gambar(960, 520);
for j = 1:6
    subplot(2,3,j);  hold on;
    h1 = plot(t(2:end-1), ukur(j,2:end-1), '-', 'Color', w(2), 'LineWidth', 5);
    h2 = plot(t(2:end-1), model(j,2:end-1), '-', 'Color', w(1), 'LineWidth', 2);
    xlim([0 t(end)]);  if j > 3, sx = 'Waktu [s]'; else, sx = ''; end
    rapi(sprintf('J%d: selisih median %.2f%%', j, 100*hasil.selisih_gazebo(j)), sx, 'Torsi [N·m]');
    if j == 2, legend([h1 h2], {'Gazebo', 'Model MATLAB'}, 'Location', 'northeast'); end
end
simpan(f, gbr, '11_model_vs_gazebo');
fprintf('\nSelisih median torsi model terhadap Gazebo [%% torsi motor]: %s\n', sprintf('%.2f  ', 100*hasil.selisih_gazebo));
if max(hasil.selisih_gazebo) > 0.005
    warning('Model berbeda dari rekaman Gazebo. Bila data robot diubah, rekam ulang dengan record_motion.py.');
end

%% ------------------------------------------------------------------ ringkasan
fprintf('\nJangkauan ujung jari: %.0f mm\n', 1000*hasil.jangkauan);
fprintf('Joint  gravitasi 0/100/200 g [N·m]   torsi motor   payload 50%% [g]   percepatan [rad/s2]\n');
for j = 1:6
    fprintf('J%d     %6.3f %6.3f %6.3f          %6.3f        %8.0f           %5.1f\n', j, T(j,:), m.eff(j), ...
            1000*hasil.payload(j), hasil.batas_percepatan(j));
end
fprintf('Torsi puncak pada batas itu: %.0f%%\n', 100*puncak);
fprintf('J1 berhenti dari kecepatan penuh dalam %.2f rad\n', m.vel(1)^2/2/hasil.batas_percepatan(1));
fprintf('Gerak contoh %.2f s, J4 asli mogok %.2f rad, jepit kubus %.1f N per jari\n', Tg, hasil.mogok_J4, hasil.jepit_kubus);
end

%% ================================================================== model
function m = baca_model(folder)
j = fileread(fullfile(folder, 'joints.yaml'));  t = fileread(fullfile(folder, 'inertials.yaml'));
for i = 1:6
    b = regexp(j, sprintf('\njoint_%d: \\{([^}]*)\\}', i), 'tokens', 'once');  b = b{1};
    m.off(:,i) = daftar(b, 'xyz');  m.ax(:,i) = daftar(b, 'axis');
    m.up(i,1) = nilai(b, 'upper');  m.eff(i,1) = nilai(b, 'effort');  m.vel(i,1) = nilai(b, 'velocity');
    m.damp(i,1) = nilai(b, 'damping');  m.fric(i,1) = nilai(b, 'friction');
    assert(nilai(b, 'lower') == -m.up(i), 'rentang joint diasumsikan simetris');
    if i == 4, m.eff4asli = nilai(b, 'effort_ungeared'); end
    [m.m(i), m.c(:,i), m.I(:,:,i)] = benda(t, sprintf('link_%d', i));
end
b = regexp(j, '\ngripper_joint: \{([^}]*)\}', 'tokens', 'once');  m.effg = nilai(b{1}, 'effort');
m.L = m.off(3, 2:4);                    % tinggi J2, J2-J3, J3-wrist center
% gripper terbuka disatukan ke link 6; letak poros dari gripper.xacro
isi = {'gripper_base',[0 0 0]; 'left_gear',[0 .014 .024]; 'right_gear',[0 -.014 .024]; 'left_pivot',[0 .007 .044]; ...
       'right_pivot',[0 -.007 .044]; 'left_finger',[0 .054 .024]; 'right_finger',[0 -.054 .024]};
for k = 1:size(isi,1)
    [mk, ck, Ik] = benda(t, isi{k,1});
    m = gabung(m, mk, ck + isi{k,2}' + [0;0;0.045], Ik);
end
end

function v = nilai(s, kunci)
v = regexp(s, ['\<' kunci ':\s*([-\d.]+)'], 'tokens', 'once');  v = str2double(v{1});
end

function v = daftar(s, kunci)
v = regexp(s, [kunci ':\s*\[([^\]]*)\]'], 'tokens', 'once');  v = sscanf(strrep(v{1}, ',', ' '), '%f');
end

function [mas, c, I] = benda(t, nama)
b = regexp(t, ['\n' nama ':([^:]*:){8}[^\n]*'], 'match', 'once');
x = regexp(b, '[:-] +(-?\d[\d.e+-]*)', 'tokens');  x = cellfun(@(y) str2double(y{1}), x);
assert(numel(x) == 10, ['inertials.yaml: ' nama]);
mas = x(1);  c = x(2:4)';  I = [x(5) x(6) x(7); x(6) x(8) x(9); x(7) x(9) x(10)];
end

function m = gabung(m, mk, ck, Ik)       % tambahkan benda ke link 6 (teorema sumbu sejajar)
M = m.m(6) + mk;  c = (m.m(6)*m.c(:,6) + mk*ck) / M;
geser = @(ms, r) ms*((r'*r)*eye(3) - r*r');
m.I(:,:,6) = m.I(:,:,6) + geser(m.m(6), m.c(:,6)-c) + Ik + geser(mk, ck-c);
m.m(6) = M;  m.c(:,6) = c;
end

function m = payload(m, mas)             % beban titik 170 mm dari wrist center (PHASE 01)
if mas > 0, m = gabung(m, mas, [0;0;0.170-0.041], zeros(3)); end
end

function q = acak(m)
q = m.up .* (2*rand(6,1)-1);
end

%% ================================================================== kinematika dan dinamika
function [p, R] = fk(m, q)
p = zeros(3,6);  R = zeros(3,3,6);  pk = [0;0;0];  Rk = eye(3);
for i = 1:6
    pk = pk + Rk*m.off(:,i);  c = cos(q(i));  s = sin(q(i));
    if m.ax(3,i), Rk = Rk*[c -s 0; s c 0; 0 0 1]; else, Rk = Rk*[c 0 s; 0 1 0; -s 0 c]; end
    p(:,i) = pk;  R(:,:,i) = Rk;
end
end

function r = p_wrist(m, q)
p = fk(m, q);  r = p(:,5);
end

function J = jacobian(m, q)              % di wrist center
[p, R] = fk(m, q);  J = zeros(6);
for i = 1:6, z = R(:,:,i)*m.ax(:,i);  J(:,i) = [silang(z, p(:,5)-p(:,i)); z]; end
end

function tau = rnea(m, q, v, a, g)       % dinamika balik Newton-Euler, semua vektor di frame base
[p, R] = fk(m, q);  om = [0;0;0];  al = om;  ac = [0;0;g];  pl = om;
F = zeros(3,6);  Nc = F;  z = F;  pc = F;
for i = 1:6
    r = p(:,i) - pl;  ac = ac + silang(al,r) + silang(om, silang(om,r));  pl = p(:,i);
    z(:,i) = R(:,:,i)*m.ax(:,i);
    al = al + z(:,i)*a(i) + silang(om, z(:,i)*v(i));  om = om + z(:,i)*v(i);
    rc = R(:,:,i)*m.c(:,i);  pc(:,i) = p(:,i) + rc;  Iw = R(:,:,i)*m.I(:,:,i)*R(:,:,i)';
    F(:,i) = m.m(i)*(ac + silang(al,rc) + silang(om, silang(om,rc)));
    Nc(:,i) = Iw*al + silang(om, Iw*om);
end
tau = zeros(6,1);  f = [0;0;0];  n = f;   % n: momen terhadap asal base
for i = 6:-1:1
    f = f + F(:,i);  n = n + Nc(:,i) + silang(pc(:,i), F(:,i));
    tau(i) = z(:,i)'*(n - silang(p(:,i), f));
end
end

function M = inersia(m, q)
M = zeros(6);  o = zeros(6,1);
for i = 1:6, e = o;  e(i) = 1;  M(:,i) = rnea(m, q, o, e, 0); end
end

function U = potensial(m, q)
[p, R] = fk(m, q);  U = 0;
for i = 1:6, r = p(:,i) + R(:,:,i)*m.c(:,i);  U = U + 9.81*m.m(i)*r(3); end
end

function E = energi(m, q, v)
E = potensial(m, q) + v'*inersia(m, q)*v/2;
end

function c = silang(a, b)
c = [a(2)*b(3)-a(3)*b(2); a(3)*b(1)-a(1)*b(3); a(1)*b(2)-a(2)*b(1)];
end

function T = gravitasi_maks(m, j)        % sampel acak lalu fminsearch di dalam batas joint
o = zeros(6,1);  bk = zeros(1,150);  Q = zeros(6,150);
for k = 1:150, Q(:,k) = acak(m);  g = rnea(m, Q(:,k), o, o, 9.81);  bk(k) = abs(g(j)); end
[~, urut] = sort(bk, 'descend');  T = 0;
for k = urut(1:3)
    [~, fv] = fminsearch(@(q) biaya(m, q, j), Q(:,k), optimset('MaxFunEvals', 900, 'MaxIter', 900, 'TolX', 1e-4, 'TolFun', 1e-6));
    T = max(T, -fv);
end
end

function y = biaya(m, q, j)
q = max(min(q(:), m.up), -m.up);  g = rnea(m, q, zeros(6,1), zeros(6,1), 9.81);  y = -abs(g(j));
end

%% ================================================================== grafik
function f = gambar(l, t)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [50 50 l t], 'PaperUnits', 'inches', 'PaperPosition', [0 0 l/100 t/100]);
try, theme(f, 'light'); catch, end       % MATLAB R2025a ke atas ikut tema gelap desktop; versi lama tidak punya theme
end

function simpan(f, folder, nama)
print(f, fullfile(folder, [nama '.png']), '-dpng', '-r130');  close(f);
end

function rapi(judul, sx, sy)
title(judul, 'FontWeight', 'bold', 'FontSize', 11);  xlabel(sx);  ylabel(sy);
set(gca, 'Box', 'off', 'TickDir', 'out', 'XColor', [.4 .4 .4], 'YColor', [.4 .4 .4], 'YGrid', 'on', 'GridColor', [.85 .85 .85], 'Layer', 'bottom');
p = get(gca, 'Position');                % sisakan ruang untuk label sumbu pada subplot
if p(3) < 0.5, set(gca, 'Position', [p(1) p(2)+0.05 p(3) p(4)-0.09]); end
end

function c = hexa(s)
c = [hex2dec(s(1:2)) hex2dec(s(3:4)) hex2dec(s(5:6))]/255;
end

function c = w(k)
d = {'257de0', 'f47230'};  c = hexa(d{k});
end

function c = tinta()
c = [.1 .1 .1];
end

function batang(Y, warna, fmt)
[n, s] = size(Y);  l = 0.78/s;
for i = 1:n
    for k = 1:s
        x = i - 0.39 + (k-1)*l;
        fill(x + [0.01 l-0.01 l-0.01 0.01], [0 0 Y(i,k) Y(i,k)], warna{k}, 'EdgeColor', 'none');
        text(x + l/2, Y(i,k), sprintf(fmt, Y(i,k)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8);
    end
end
xlim([0.4 n+0.6]);
end

function legenda(warna, nama, lokasi)
h = cell(1, numel(nama));
for k = 1:numel(nama), h{k} = plot(NaN, NaN, 's', 'MarkerSize', 9, 'Color', warna{k}, 'MarkerFaceColor', warna{k}); end
legend([h{:}], nama, 'Location', lokasi);
end

function garis(y, nama)
x = xlim();  plot(x, [y y], '--', 'Color', [.4 .4 .4]);  xlim(x);
text(x(1) + 0.01*diff(x), y, nama, 'VerticalAlignment', 'bottom', 'FontSize', 8);
end

function peta(x, y, Z, judul, sx, sy)
imagesc(x*180/pi, y*180/pi, Z);  axis xy;
a = cellfun(@hexa, {'cce3fd','84b9f3','338ced','1b64be','0e3d7e'}, 'UniformOutput', false);
colormap(interp1(linspace(0,1,5), vertcat(a{:}), linspace(0,1,64)));  colorbar;
rapi(judul, sx, sy);  set(gca, 'YGrid', 'off');
end

function [x, z] = raster(x, z, d)
u = unique(round([x(:) z(:)]/d), 'rows')*d;  x = u(:,1);  z = u(:,2);
end
