"""Chay thu 1 chu trinh cua AGV lat khay tren san thu (scene.xml).

  python demo.py              # mo cua so viewer va xem robot chay
  python demo.py --headless   # khong mo cua so, chi in so do ra terminal

Chu trinh: o (0,0) -> chay toi o (0.8,0) -> quay trai 90 do (lo nam ben PHAI)
-> lat khay 40 do do kien xuong lo -> ha khay -> quay dau -> ve o (0,0).

Vi tri robot lay tu mo phong (thay cho camera QR + encoder + IMU) cho gon.
"""
import argparse
import math
import time

import mujoco
import mujoco.viewer
import numpy as np

R_WHEEL = 0.075      # ban kinh banh (m)
TRACK = 0.36         # khoang cach 2 banh (m)
V_MAX = 1.2          # m/s
A_MAX = 0.8          # m/s^2 - gioi han de kien khong truot
W_MAX = 2.0          # rad/s khi quay tai cho
P_DUMP = 6e5         # 6 bar


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class AGV:
    def __init__(self, model, data, viewer=None):
        self.m, self.d, self.viewer = model, data, viewer
        self.v = 0.0      # van toc thang dang ra lenh
        self.w = 0.0      # van toc goc dang ra lenh
        self.dt = model.opt.timestep

    # ---------- doc trang thai ----------
    def pose(self):
        q = self.d.joint('agv_root').qpos
        x, y = q[0], q[1]
        qw, qx, qy, qz = q[3:7]
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return x, y, yaw

    def sensor(self, name):
        return self.d.sensor(name).data.copy()

    # ---------- buoc mo phong ----------
    def step(self, v, w):
        # gioi han gia toc thang
        dv = np.clip(v - self.v, -A_MAX * self.dt, A_MAX * self.dt)
        self.v += dv
        self.w = w
        wl = (self.v - self.w * TRACK / 2) / R_WHEEL
        wr = (self.v + self.w * TRACK / 2) / R_WHEEL
        self.d.actuator('wheel_left').ctrl = wl
        self.d.actuator('wheel_right').ctrl = wr
        mujoco.mj_step(self.m, self.d)
        if self.viewer is not None:
            self.viewer.sync()
            time.sleep(self.dt)          # chay gan thoi gian thuc
        self.safety_check()

    def safety_check(self):
        # cam bien hut san: tren san do ~0.026 m, tren lo do xa hon han (hoac -1 = khong thay gi)
        for n in ('cliff_fl', 'cliff_fr', 'cliff_rl', 'cliff_rr'):
            r = self.sensor(n)[0]
            if r < 0 or r > 0.06:
                print(f'  [CANH BAO] {n} = {r:.3f} m -> sap toi mep lo!')
        if self.sensor('bumper_front')[0] > 0 or self.sensor('bumper_rear')[0] > 0:
            print('  [DUNG KHAN] cham can va')

    def wait(self, seconds):
        t_end = self.d.time + seconds
        while self.d.time < t_end:
            self.step(0.0, 0.0)

    # ---------- chay toi 1 diem, bam doan thang ----------
    def go_to(self, gx, gy):
        sx, sy, _ = self.pose()
        seg = math.atan2(gy - sy, gx - sx)
        print(f'-> chay toi ({gx:.2f}, {gy:.2f})')
        while True:
            x, y, yaw = self.pose()
            # do lech ngang so voi doan thang (duong = lech trai)
            e = -math.sin(seg) * (x - sx) + math.cos(seg) * (y - sy)
            # quang duong con lai doc theo doan
            d_left = math.cos(seg) * (gx - x) + math.sin(seg) * (gy - y)
            if d_left < 0.003:
                break
            w = 4.0 * wrap(seg - math.atan(1.5 * e) - yaw)
            v = min(V_MAX, math.sqrt(2 * A_MAX * d_left))
            self.step(v, w)
        self.v = 0.0
        self.wait(0.3)
        x, y, _ = self.pose()
        print(f'   dung tai ({x:.3f}, {y:.3f}), lech {math.hypot(gx - x, gy - y) * 100:.1f} cm')

    # ---------- quay tai cho ----------
    def turn_to(self, target_deg):
        target = math.radians(target_deg)
        print(f'-> quay toi {target_deg:.0f} do')
        while True:
            err = wrap(target - self.pose()[2])
            if abs(err) < math.radians(0.5):
                break
            w = np.clip(4.0 * err, -W_MAX, W_MAX)
            self.step(0.0, w)
        self.wait(0.3)

    # ---------- do kien ----------
    def dump(self):
        print('-> lat khay')
        self.d.actuator('tray_cylinder').ctrl = P_DUMP
        t0 = self.d.time
        while math.degrees(self.sensor('tray_angle')[0]) < 39.5:   # cong tac tu "day het"
            self.step(0.0, 0.0)
        print(f'   khay toi 40 do sau {self.d.time - t0:.2f} s')
        self.wait(0.5)
        pkg = min(self.sensor('tof_pkg_1')[0], self.sensor('tof_pkg_2')[0])
        print(f'   cam bien co kien do {pkg:.2f} m -> {"KHAY TRONG" if pkg > 0.45 or pkg < 0 else "VAN CON KIEN"}')
        self.d.actuator('tray_cylinder').ctrl = 0.0      # xa khi, khay tu ha
        t0 = self.d.time
        while math.degrees(self.sensor('tray_angle')[0]) > 1.0:    # cong tac "khay ha het"
            self.step(0.0, 0.0)
        print(f'   khay ve ngang sau {self.d.time - t0:.2f} s')


def run(agv):
    agv.wait(0.5)                                     # cho kien nam yen tren khay
    pkg = min(agv.sensor('tof_pkg_1')[0], agv.sensor('tof_pkg_2')[0])
    print(f'Co kien tren khay: {pkg:.3f} m')
    agv.go_to(0.8, 0.0)
    agv.turn_to(90)                                   # lo (1.6, 0) nam ben phai robot
    agv.dump()
    agv.wait(1.0)
    px, py, pz = agv.d.joint('parcel').qpos[:3]
    in_bag = abs(px - 1.6) < 0.3 and abs(py) < 0.3 and pz < -0.5
    print(f'Kien o ({px:.2f}, {py:.2f}, {pz:.2f}) -> {"VAO BAO" if in_bag else "KHONG VAO BAO"}')
    agv.turn_to(180)
    agv.go_to(0.0, 0.0)
    print(f'Xong, thoi gian mo phong {agv.d.time:.1f} s')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--headless', action='store_true')
    args = ap.parse_args()

    model = mujoco.MjModel.from_xml_path('scene.xml')
    data = mujoco.MjData(model)
    if args.headless:
        run(AGV(model, data))
    else:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            run(AGV(model, data, viewer))
            while viewer.is_running():               # giu cua so cho toi khi dong
                viewer.sync()
                time.sleep(0.02)


if __name__ == '__main__':
    main()
