#!/usr/bin/env python3
"""
Coupled 2-layer DCIR (DC IR-Drop) + Steady-State Thermal Simulation
for GD_test_itr_3 (Motor/Gate Driver Board).

Operating point:
  - Input:  J2.2 (/VM) = 24.0 V, J2.1 (GND) = 0.0 V
  - Output: J1.1 (/OUTA) -> 10.0 A -> Motor Load -> J1.2 (/OUTB)
  - Active H-bridge diagonal (forward):
      High-side A ON: Q1, Q3 (Rds(on) = 3.6 mOhm each)
      Low-side  B ON: Q6, Q8 (Rds(on) = 3.6 mOhm each)
      OFF (open):     Q2, Q4, Q5, Q7
      Shunt:          R21 (3.0 mOhm) between Net-(D3-A) and GND
  - Stackup: 2 oz Cu (70 um) F.Cu / 1.51 mm FR-4 / 2 oz Cu (70 um) B.Cu
  - Ambient: 40.0 C, natural convection + radiation h_eff = 12.0 W/(m^2*K) per side
"""

import math
import os
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np
from PIL import Image
import scipy.sparse as sp
import scipy.sparse.csgraph as csgraph
import scipy.sparse.linalg as spla

# ---------------------------------------------------------------------------
# Paths & Physical Parameters
# ---------------------------------------------------------------------------
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BOARD_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
PCB_PATH = os.path.join(BOARD_DIR, "GD_test_itr_3.kicad_pcb")
OUT_DIR = SCRIPT_DIR

# Board Edge.Cuts bounding box (mm)
X_MIN, X_MAX = 103.54, 196.97
Y_MIN, Y_MAX = 64.00, 116.00
BOARD_W_MM = X_MAX - X_MIN  # 93.43 mm
BOARD_H_MM = Y_MAX - Y_MIN  # 52.00 mm

# Stackup (m)
T_CU = 70e-6       # 2 oz copper
T_FR4 = 1.51e-3    # FR-4 core thickness
T_PLATING = 25e-6  # Typical via barrel plating thickness

# Electrical / Thermal constants
RHO_CU_20 = 1.68e-8   # Ohm*m at 20 C
ALPHA_CU = 0.00393    # 1/K
K_CU = 385.0          # W/(m*K)
K_FR4_XY = 0.35       # W/(m*K) in-plane
K_FR4_Z = 0.30        # W/(m*K) through-plane
H_EFF = 12.0          # W/(m^2*K) convection + radiation per side
T_AMB = 40.0          # C

# Operating point
V_IN = 24.0           # V
I_LOAD = 10.0         # A
R_MOSFET = 3.6e-3     # Ohm
R_SHUNT = 3.0e-3      # Ohm
R_PAD_CONTACT = 0.05e-3  # Ohm distributed across each aux pad's copper pixels

# Key pads (board coordinates in mm, sizes in mm, layers)
PADS = {
    "J2.2_VM":   {"x": 111.750, "y":  98.150, "w": 4.1, "h": 4.1, "layers": ("F.Cu", "B.Cu"), "shape": "circle", "drill": 2.7},
    "J2.1_GND":  {"x": 111.750, "y": 105.350, "w": 4.1, "h": 4.1, "layers": ("F.Cu", "B.Cu"), "shape": "rect",   "drill": 2.7},
    "J1.1_OUTA": {"x": 188.550, "y":  95.050, "w": 4.1, "h": 4.1, "layers": ("F.Cu", "B.Cu"), "shape": "rect",   "drill": 2.7},
    "J1.2_OUTB": {"x": 188.550, "y":  87.850, "w": 4.1, "h": 4.1, "layers": ("F.Cu", "B.Cu"), "shape": "circle", "drill": 2.7},
    "Q1.2_D":    {"x": 153.710, "y":  99.188, "w": 6.4, "h": 5.8, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "Q1.3_S":    {"x": 160.010, "y":  96.907, "w": 2.2, "h": 1.2, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "Q3.2_D":    {"x": 153.585, "y": 108.390, "w": 6.4, "h": 5.8, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "Q3.3_S":    {"x": 159.885, "y": 106.110, "w": 2.2, "h": 1.2, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "Q6.2_D":    {"x": 171.675, "y":  79.475, "w": 6.4, "h": 5.8, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "Q6.3_S":    {"x": 177.975, "y":  77.195, "w": 2.2, "h": 1.2, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "Q8.2_D":    {"x": 171.625, "y":  70.435, "w": 6.4, "h": 5.8, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "Q8.3_S":    {"x": 177.925, "y":  68.155, "w": 2.2, "h": 1.2, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "R21.1_GND": {"x": 165.100, "y":  89.150, "w": 1.4, "h": 3.35, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
    "R21.2_D3A": {"x": 171.200, "y":  89.150, "w": 1.4, "h": 3.35, "layers": ("F.Cu",), "shape": "rect", "drill": 0.0},
}

BRIDGES = [
    ("Q1",  "Q1.2_D",    "Q1.3_S",    R_MOSFET, "Q1.2_D"),
    ("Q3",  "Q3.2_D",    "Q3.3_S",    R_MOSFET, "Q3.2_D"),
    ("Q6",  "Q6.2_D",    "Q6.3_S",    R_MOSFET, "Q6.2_D"),
    ("Q8",  "Q8.2_D",    "Q8.3_S",    R_MOSFET, "Q8.2_D"),
    ("R21", "R21.2_D3A", "R21.1_GND", R_SHUNT,  "R21_BODY"),
]


def rho_cu(temp_c):
    return RHO_CU_20 * (1.0 + ALPHA_CU * (temp_c - 20.0))


def parse_vias_and_tht_pads(pcb_path):
    """Parse all vias and THT pads (with drills) from the KiCad PCB file."""
    with open(pcb_path, "r", encoding="utf-8") as fh:
        text = fh.read()

    vias = []
    for blk in text.split("\n\t(via")[1:]:
        end_i = blk.find("\n\t)")
        vb = blk[:end_i] if end_i != -1 else blk[:500]
        at_m = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)\)', vb)
        sz_m = re.search(r'\(size\s+([-\d.]+)\)', vb)
        dr_m = re.search(r'\(drill\s+([-\d.]+)\)', vb)
        net_m = re.search(r'\(net\s+"([^"]*)"\)', vb)
        if at_m and dr_m:
            vias.append({
                "x": float(at_m.group(1)),
                "y": float(at_m.group(2)),
                "size": float(sz_m.group(1)) if sz_m else 0.6,
                "drill": float(dr_m.group(1)),
                "net": net_m.group(1) if net_m else "",
                "kind": "via",
            })

    tht_pads = []
    for blk in text.split("\n\t(footprint ")[1:]:
        ref_m = re.search(r'\(property "Reference" "([^"]+)"', blk)
        ref = ref_m.group(1) if ref_m else "?"
        at_f = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', blk)
        if not at_f:
            continue
        fx, fy = float(at_f.group(1)), float(at_f.group(2))
        frot = float(at_f.group(3)) if at_f.group(3) else 0.0
        a = math.radians(frot)
        ca, sa = math.cos(a), math.sin(a)

        for pad_blk in blk.split("\n\t\t(pad ")[1:]:
            end_i = pad_blk.find("\n\t\t)")
            pb = pad_blk[:end_i] if end_i != -1 else pad_blk[:600]
            if "thru_hole" not in pb.splitlines()[0]:
                continue
            at_p = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)', pb)
            dr_p = re.search(r'\(drill\s+(?:oval\s+)?([-\d.]+)(?:\s+([-\d.]+))?', pb)
            sz_p = re.search(r'\(size\s+([-\d.]+)\s+([-\d.]+)', pb)
            net_p = re.search(r'\(net\s+"([^"]*)"\)', pb)
            if not (at_p and dr_p and net_p):
                continue
            px, py = float(at_p.group(1)), float(at_p.group(2))
            bx = fx + px * ca + py * sa
            by = fy - px * sa + py * ca
            d1 = float(dr_p.group(1))
            d2 = float(dr_p.group(2)) if dr_p.group(2) else d1
            tht_pads.append({
                "x": bx,
                "y": by,
                "size": max(float(sz_p.group(1)), float(sz_p.group(2))) if sz_p else d1 + 0.6,
                "drill": 0.5 * (d1 + d2),
                "net": net_p.group(1),
                "kind": f"tht:{ref}",
            })
    return vias, tht_pads


def export_copper_masks(dx_mm):
    """Export F.Cu and B.Cu from KiCad via SVG and rasterize to boolean masks."""
    env = os.environ.copy()
    env["XDG_CONFIG_HOME"] = "/tmp/kicad_cfg"
    env["XDG_DATA_HOME"] = "/tmp/kicad_data"
    os.makedirs(env["XDG_CONFIG_HOME"], exist_ok=True)
    os.makedirs(env["XDG_DATA_HOME"], exist_ok=True)

    with tempfile.TemporaryDirectory() as td:
        masks = {}
        w_px = int(round(BOARD_W_MM / dx_mm))
        h_px = int(round(BOARD_H_MM / dx_mm))
        for layer in ("F.Cu", "B.Cu"):
            svg_path = os.path.join(td, f"{layer}.svg")
            png_path = os.path.join(td, f"{layer}.png")
            cmd = [
                "kicad-cli", "pcb", "export", "svg",
                "--layers", layer,
                "--mode-single",
                "--black-and-white",
                "--exclude-drawing-sheet",
                "--fit-page-to-board",
                "--drill-shape-opt", "0",
                "-o", svg_path,
                PCB_PATH,
            ]
            r = subprocess.run(cmd, env=env, capture_output=True, text=True)
            if r.returncode != 0:
                raise RuntimeError(f"SVG export failed for {layer}: {r.stderr}")

            # Verify SVG viewBox & dimensions
            tree = ET.parse(svg_path)
            root = tree.getroot()
            vb = root.attrib.get("viewBox", "")
            print(f"  SVG {layer}: width={root.attrib.get('width')} height={root.attrib.get('height')} viewBox=({vb})")

            # Ensure white background when rasterizing transparent SVG
            r2 = subprocess.run(
                ["rsvg-convert", "-b", "#ffffff", "-w", str(w_px), "-h", str(h_px), "-o", png_path, svg_path],
                capture_output=True, text=True,
            )
            if r2.returncode != 0:
                raise RuntimeError(f"rsvg-convert failed for {layer}: {r2.stderr}")

            arr = np.array(Image.open(png_path).convert("L"))
            # In black-and-white mode, copper is black (< 128)
            masks[layer] = arr < 128

        # Confirm exact alignment with Edge.Cuts by exporting Edge.Cuts and printing its bbox
        edge_svg = os.path.join(td, "edge.svg")
        edge_png = os.path.join(td, "edge.png")
        subprocess.run([
            "kicad-cli", "pcb", "export", "svg",
            "--layers", "Edge.Cuts",
            "--mode-single",
            "--black-and-white",
            "--exclude-drawing-sheet",
            "--fit-page-to-board",
            "--drill-shape-opt", "0",
            "-o", edge_svg,
            PCB_PATH,
        ], env=env, check=True, capture_output=True, text=True)
        etree = ET.parse(edge_svg)
        eroot = etree.getroot()
        print(f"  SVG Edge.Cuts: width={eroot.attrib.get('width')} height={eroot.attrib.get('height')} viewBox=({eroot.attrib.get('viewBox', '')})")
        subprocess.run(
            ["rsvg-convert", "-b", "#ffffff", "-w", str(w_px), "-h", str(h_px), "-o", edge_png, edge_svg],
            check=True, capture_output=True, text=True,
        )
        earr = np.array(Image.open(edge_png).convert("L")) < 128
        ys, xs = np.where(earr)
        if len(xs) > 0:
            print(f"  Edge.Cuts raster bbox: x=[{xs.min()}, {xs.max()}]/{w_px-1}, y=[{ys.min()}, {ys.max()}]/{h_px-1}")

        # Actual cell pitch
        dx = (BOARD_W_MM / w_px) * 1e-3
        dy = (BOARD_H_MM / h_px) * 1e-3
        return masks["F.Cu"], masks["B.Cu"], dx, dy, h_px, w_px


def mm_to_rc(x_mm, y_mm, h_px, w_px):
    col = int(round((x_mm - X_MIN) / BOARD_W_MM * (w_px - 1)))
    row = int(round((y_mm - Y_MIN) / BOARD_H_MM * (h_px - 1)))
    col = max(0, min(w_px - 1, col))
    row = max(0, min(h_px - 1, row))
    return row, col


def get_pad_pixels(pad_spec, f_mask, b_mask, h_px, w_px):
    """Return list of (layer_idx, row, col) copper pixels inside a pad."""
    xs = np.linspace(X_MIN, X_MAX, w_px)
    ys = np.linspace(Y_MIN, Y_MAX, h_px)
    cx, cy = pad_spec["x"], pad_spec["y"]
    hw, hh = pad_spec["w"] * 0.48, pad_spec["h"] * 0.48
    dr = pad_spec["drill"] * 0.5

    c_lo = max(0, int(np.searchsorted(xs, cx - hw - 0.1)))
    c_hi = min(w_px, int(np.searchsorted(xs, cx + hw + 0.1)))
    r_lo = max(0, int(np.searchsorted(ys, cy - hh - 0.1)))
    r_hi = min(h_px, int(np.searchsorted(ys, cy + hh + 0.1)))

    pxs = []
    for l_name in pad_spec["layers"]:
        l_idx = 0 if l_name == "F.Cu" else 1
        mask = f_mask if l_idx == 0 else b_mask
        sub_x = xs[c_lo:c_hi][None, :] - cx
        sub_y = ys[r_lo:r_hi][:, None] - cy
        if pad_spec["shape"] == "circle":
            inside = (sub_x ** 2 + sub_y ** 2) <= (hw ** 2)
        else:
            inside = (np.abs(sub_x) <= hw) & (np.abs(sub_y) <= hh)
        if dr > 0:
            inside &= (sub_x ** 2 + sub_y ** 2) >= (dr ** 2)
        sel = inside & mask[r_lo:r_hi, c_lo:c_hi]
        rr, cc = np.where(sel)
        for r, c in zip(rr + r_lo, cc + c_lo):
            pxs.append((l_idx, int(r), int(c)))
    return pxs


def build_copper_graph(f_mask, b_mask, vias_and_tht, dx, dy, h_px, w_px):
    """Assign node IDs to active copper pixels and return edge arrays."""
    node_id = np.full((2, h_px, w_px), -1, dtype=np.int32)
    f_pts = np.argwhere(f_mask)
    b_pts = np.argwhere(b_mask)
    n_f = len(f_pts)
    n_b = len(b_pts)
    n_cu = n_f + n_b
    node_id[0, f_pts[:, 0], f_pts[:, 1]] = np.arange(n_f, dtype=np.int32)
    node_id[1, b_pts[:, 0], b_pts[:, 1]] = np.arange(n_f, n_cu, dtype=np.int32)

    u_list, v_list, g_base_list = [], [], []
    # In-plane horizontal edges (per layer): conductance factor = (dy/dx) * T_CU
    for l_idx in (0, 1):
        a = node_id[l_idx, :, :-1]
        b = node_id[l_idx, :, 1:]
        m = (a >= 0) & (b >= 0)
        u_list.append(a[m])
        v_list.append(b[m])
        g_base_list.append(np.full(m.sum(), (dy / dx) * T_CU, dtype=np.float64))

        # Vertical edges
        a = node_id[l_idx, :-1, :]
        b = node_id[l_idx, 1:, :]
        m = (a >= 0) & (b >= 0)
        u_list.append(a[m])
        v_list.append(b[m])
        g_base_list.append(np.full(m.sum(), (dx / dy) * T_CU, dtype=np.float64))

    # Via & THT barrel connections between F.Cu and B.Cu
    via_edges = []
    for item in vias_and_tht:
        r, c = mm_to_rc(item["x"], item["y"], h_px, w_px)
        nf = int(node_id[0, r, c])
        nb = int(node_id[1, r, c])
        if nf < 0 or nb < 0:
            # Search 1-pixel ring around drill center (drill hole removes center pixel)
            best = None
            for dr_i in (-1, 0, 1, -2, 2):
                for dc_i in (-1, 0, 1, -2, 2):
                    rr = max(0, min(h_px - 1, r + dr_i))
                    cc = max(0, min(w_px - 1, c + dc_i))
                    if nf < 0 and node_id[0, rr, cc] >= 0:
                        nf = int(node_id[0, rr, cc])
                    if nb < 0 and node_id[1, rr, cc] >= 0:
                        nb = int(node_id[1, rr, cc])
            # For large THT pads (J1, J2), connect around the drill perimeter
        if nf >= 0 and nb >= 0:
            d_drill = item["drill"] * 1e-3
            d_eff = max(d_drill - T_PLATING, 0.1e-3)
            area = math.pi * d_eff * T_PLATING
            g_geom = area / T_FR4  # Multiply by 1/rho_cu(T)
            via_edges.append((nf, nb, g_geom, item["x"], item["y"], r, c, item["kind"], item["net"], item["drill"]))

    u_all = np.concatenate(u_list)
    v_all = np.concatenate(v_list)
    g_geom_all = np.concatenate(g_base_list)
    return node_id, n_cu, u_all, v_all, g_geom_all, via_edges


def check_isolation(node_id, n_cu, u_all, v_all, via_edges, f_mask, b_mask, h_px, w_px):
    """Verify the 5 key nets lie in 5 distinct connected components before bridging."""
    rows = [u_all, v_all]
    cols = [v_all, u_all]
    if via_edges:
        vn = np.array([e[0] for e in via_edges], dtype=np.int32)
        vb = np.array([e[1] for e in via_edges], dtype=np.int32)
        rows.extend([vn, vb])
        cols.extend([vb, vn])
    rr = np.concatenate(rows)
    cc = np.concatenate(cols)
    adj = sp.csr_matrix((np.ones(len(rr), dtype=np.int8), (rr, cc)), shape=(n_cu, n_cu))
    _, labels = csgraph.connected_components(adj, directed=False)

    check_pads = ["J2.2_VM", "J1.1_OUTA", "J1.2_OUTB", "R21.2_D3A", "J2.1_GND"]
    pad_comps = {}
    for name in check_pads:
        pxs = get_pad_pixels(PADS[name], f_mask, b_mask, h_px, w_px)
        if not pxs:
            raise RuntimeError(f"No copper pixels found for pad {name}")
        comps = {int(labels[node_id[l, r, c]]) for l, r, c in pxs}
        pad_comps[name] = comps
        print(f"  Pre-bridge pad {name:10s}: {len(pxs):4d} px, component(s)={comps}")

    # Ensure pairwise disjoint
    keys = list(pad_comps.keys())
    for i in range(len(keys)):
        for j in range(i + 1, len(keys)):
            overlap = pad_comps[keys[i]] & pad_comps[keys[j]]
            if overlap:
                print(f"  [SHORT!] {keys[i]} and {keys[j]} share component {overlap}")
                return False
    return True


def solve_dcir(node_id, n_cu, u_all, v_all, g_geom_all, via_edges, f_mask, b_mask, dx, dy, h_px, w_px, temp_field):
    """Solve sparse DCIR system G V = I using temperature-dependent copper resistivity."""
    # Map copper node index -> (layer, row, col)
    node_lrc = np.zeros((n_cu, 3), dtype=np.int32)
    f_pts = np.argwhere(f_mask)
    b_pts = np.argwhere(b_mask)
    n_f = len(f_pts)
    node_lrc[:n_f, 0] = 0
    node_lrc[:n_f, 1:] = f_pts
    node_lrc[n_f:, 0] = 1
    node_lrc[n_f:, 1:] = b_pts

    # Edge conductances at local average temperature
    t_u = temp_field[node_lrc[u_all, 0], node_lrc[u_all, 1], node_lrc[u_all, 2]]
    t_v = temp_field[node_lrc[v_all, 0], node_lrc[v_all, 1], node_lrc[v_all, 2]]
    g_edge = g_geom_all / rho_cu(0.5 * (t_u + t_v))

    # Via conductances
    vn = np.array([e[0] for e in via_edges], dtype=np.int32)
    vb = np.array([e[1] for e in via_edges], dtype=np.int32)
    vg_geom = np.array([e[2] for e in via_edges], dtype=np.float64)
    vt_avg = 0.5 * (
        temp_field[node_lrc[vn, 0], node_lrc[vn, 1], node_lrc[vn, 2]]
        + temp_field[node_lrc[vb, 0], node_lrc[vb, 1], node_lrc[vb, 2]]
    )
    g_via = vg_geom / rho_cu(vt_avg)

    # Auxiliary nodes for each unique pad referenced by sources/sinks/bridges
    aux_names = sorted(PADS.keys())
    aux_idx = {name: n_cu + i for i, name in enumerate(aux_names)}
    n_tot = n_cu + len(aux_names)

    r_list = [u_all, v_all, vn, vb]
    c_list = [v_all, u_all, vb, vn]
    val_list = [-g_edge, -g_edge, -g_via, -g_via]
    diag = np.zeros(n_tot, dtype=np.float64)
    np.add.at(diag, u_all, g_edge)
    np.add.at(diag, v_all, g_edge)
    np.add.at(diag, vn, g_via)
    np.add.at(diag, vb, g_via)

    # Attach each aux pad node to its copper pixels with distributed contact resistance
    for name in aux_names:
        pxs = get_pad_pixels(PADS[name], f_mask, b_mask, h_px, w_px)
        p_nodes = np.array([node_id[l, r, c] for l, r, c in pxs], dtype=np.int32)
        g_c = (1.0 / R_PAD_CONTACT) / len(p_nodes)
        a_id = aux_idx[name]
        a_arr = np.full(len(p_nodes), a_id, dtype=np.int32)
        r_list.extend([a_arr, p_nodes])
        c_list.extend([p_nodes, a_arr])
        val_list.extend([np.full(len(p_nodes), -g_c), np.full(len(p_nodes), -g_c)])
        diag[a_id] += g_c * len(p_nodes)
        np.add.at(diag, p_nodes, g_c)

    # Bridge MOSFETs and shunt R21
    for _, p_from, p_to, r_ohm, _ in BRIDGES:
        i1, i2 = aux_idx[p_from], aux_idx[p_to]
        gb = 1.0 / r_ohm
        r_list.extend([np.array([i1, i2], dtype=np.int32)])
        c_list.extend([np.array([i2, i1], dtype=np.int32)])
        val_list.extend([np.array([-gb, -gb])])
        diag[i1] += gb
        diag[i2] += gb

    # Small leakage conductance to prevent singular floating copper islands
    diag[:n_cu] += 1e-12

    rr = np.concatenate(r_list + [np.arange(n_tot, dtype=np.int32)])
    cc = np.concatenate(c_list + [np.arange(n_tot, dtype=np.int32)])
    vv = np.concatenate(val_list + [diag])
    G = sp.coo_matrix((vv, (rr, cc)), shape=(n_tot, n_tot)).tocsr()

    rhs = np.zeros(n_tot, dtype=np.float64)
    # Current injection at output XT60 (J1): extract 10 A from OUTA, return 10 A to OUTB
    rhs[aux_idx["J1.1_OUTA"]] = -I_LOAD
    rhs[aux_idx["J1.2_OUTB"]] = +I_LOAD

    # Enforce Dirichlet boundary conditions at input XT60 (J2)
    dirichlet = {aux_idx["J2.2_VM"]: V_IN, aux_idx["J2.1_GND"]: 0.0}
    G_lil = G.tolil()
    for idx, val in dirichlet.items():
        # Adjust RHS for columns of Dirichlet nodes before zeroing
        col = G[:, idx].toarray().ravel()
        rhs -= col * val
        G_lil[:, idx] = 0.0
        G_lil[idx, :] = 0.0
        G_lil[idx, idx] = 1.0
        rhs[idx] = val

    V = spla.spsolve(G_lil.tocsr(), rhs)

    # Extract input current from J2.2_VM (sum of currents leaving Dirichlet node into copper)
    i_vm_in = float(G[aux_idx["J2.2_VM"], :].dot(V))
    i_gnd_out = float(-G[aux_idx["J2.1_GND"], :].dot(V))

    # Bridge currents & powers
    bridge_results = {}
    for bname, p_from, p_to, r_ohm, _ in BRIDGES:
        v1, v2 = float(V[aux_idx[p_from]]), float(V[aux_idx[p_to]])
        curr = (v1 - v2) / r_ohm
        bridge_results[bname] = {"I": curr, "dV": v1 - v2, "P": curr * curr * r_ohm, "V1": v1, "V2": v2}

    # Edge Joule heating and current density per copper pixel
    dv_edge = V[u_all] - V[v_all]
    i_edge = dv_edge * g_edge
    p_edge = dv_edge * i_edge

    # Accumulate power per copper pixel (half of each incident edge)
    p_cu = np.zeros((2, h_px, w_px), dtype=np.float64)
    jx = np.zeros((2, h_px, w_px), dtype=np.float64)
    jy = np.zeros((2, h_px, w_px), dtype=np.float64)
    # Classify horizontal vs vertical edges by comparing row/col
    lu, ru, cu = node_lrc[u_all, 0], node_lrc[u_all, 1], node_lrc[u_all, 2]
    lv, rv, cv = node_lrc[v_all, 0], node_lrc[v_all, 1], node_lrc[v_all, 2]
    is_h = ru == rv
    is_v = cu == cv

    # Current density A/mm^2: I / (dy * T_CU) in m^2 * 1e-6
    j_h = (i_edge[is_h] / (dy * T_CU)) * 1e-6
    j_v = (i_edge[is_v] / (dx * T_CU)) * 1e-6

    np.add.at(jx, (lu[is_h], ru[is_h], cu[is_h]), 0.5 * j_h)
    np.add.at(jx, (lv[is_h], rv[is_h], cv[is_h]), 0.5 * j_h)
    np.add.at(jy, (lu[is_v], ru[is_v], cu[is_v]), 0.5 * j_v)
    np.add.at(jy, (lv[is_v], rv[is_v], cv[is_v]), 0.5 * j_v)
    j_mag = np.sqrt(jx ** 2 + jy ** 2)

    np.add.at(p_cu, (lu, ru, cu), 0.5 * p_edge)
    np.add.at(p_cu, (lv, rv, cv), 0.5 * p_edge)

    # Via currents & Joule heating
    dv_via = V[vn] - V[vb]
    i_via = dv_via * g_via
    p_via = dv_via * i_via
    via_results = []
    for k, e in enumerate(via_edges):
        nf, nb, _, vx, vy, vr, vc, vkind, vnet, vdrill = e
        p_cu[0, vr, vc] += 0.5 * p_via[k]
        p_cu[1, vr, vc] += 0.5 * p_via[k]
        via_results.append((abs(float(i_via[k])), float(p_via[k]), vx, vy, vkind, vnet, vdrill))
    via_results.sort(reverse=True, key=lambda x: x[0])

    # Voltage field (NaN where no copper)
    v_field = np.full((2, h_px, w_px), np.nan, dtype=np.float64)
    v_field[0, f_pts[:, 0], f_pts[:, 1]] = V[:n_f]
    v_field[1, b_pts[:, 0], b_pts[:, 1]] = V[n_f:n_cu]

    pad_v = {name: float(V[aux_idx[name]]) for name in aux_names}

    return {
        "v_field": v_field,
        "j_mag": j_mag,
        "p_cu": p_cu,
        "p_cu_total": float(p_edge.sum()),
        "p_via_total": float(p_via.sum()),
        "bridge_results": bridge_results,
        "via_results": via_results,
        "pad_v": pad_v,
        "i_vm_in": i_vm_in,
        "i_gnd_out": i_gnd_out,
    }


def solve_thermal(f_mask, b_mask, via_edges, dx, dy, h_px, w_px, dcir):
    """Solve steady-state 2-layer thermal conduction with convection/radiation to T_amb."""
    n_plane = h_px * w_px
    n_tot = 2 * n_plane
    area = dx * dy

    # In-plane thermal conductance thickness product: k_eff * t_eff (W/K)
    k_top = K_FR4_XY * (0.5 * T_FR4) + np.where(f_mask, K_CU * T_CU, 0.0)
    k_bot = K_FR4_XY * (0.5 * T_FR4) + np.where(b_mask, K_CU * T_CU, 0.0)

    def idx(layer, r, c):
        return layer * n_plane + r * w_px + c

    r_list, c_list, val_list = [], [], []
    diag = np.zeros(n_tot, dtype=np.float64)

    for l_idx, kp in ((0, k_top), (1, k_bot)):
        # Horizontal neighbors
        k_h = 2.0 * kp[:, :-1] * kp[:, 1:] / np.maximum(kp[:, :-1] + kp[:, 1:], 1e-18)
        g_h = k_h * (dy / dx)
        rr_h, cc_h = np.meshgrid(np.arange(h_px), np.arange(w_px - 1), indexing="ij")
        a = idx(l_idx, rr_h, cc_h).ravel()
        b = idx(l_idx, rr_h, cc_h + 1).ravel()
        gv = g_h.ravel()
        r_list.extend([a, b])
        c_list.extend([b, a])
        val_list.extend([-gv, -gv])
        np.add.at(diag, a, gv)
        np.add.at(diag, b, gv)

        # Vertical neighbors
        k_v = 2.0 * kp[:-1, :] * kp[1:, :] / np.maximum(kp[:-1, :] + kp[1:, :], 1e-18)
        g_v = k_v * (dx / dy)
        rr_v, cc_v = np.meshgrid(np.arange(h_px - 1), np.arange(w_px), indexing="ij")
        a = idx(l_idx, rr_v, cc_v).ravel()
        b = idx(l_idx, rr_v + 1, cc_v).ravel()
        gv = g_v.ravel()
        r_list.extend([a, b])
        c_list.extend([b, a])
        val_list.extend([-gv, -gv])
        np.add.at(diag, a, gv)
        np.add.at(diag, b, gv)

    # Through-plane conduction (top <-> bottom) through FR-4
    g_z = np.full((h_px, w_px), K_FR4_Z * area / T_FR4, dtype=np.float64)
    # Add thermal via barrels
    for e in via_edges:
        _, _, g_geom, _, _, vr, vc, _, _, _ = e
        g_z[vr, vc] += K_CU * g_geom
    rr_z, cc_z = np.meshgrid(np.arange(h_px), np.arange(w_px), indexing="ij")
    a = idx(0, rr_z, cc_z).ravel()
    b = idx(1, rr_z, cc_z).ravel()
    gz = g_z.ravel()
    r_list.extend([a, b])
    c_list.extend([b, a])
    val_list.extend([-gz, -gz])
    np.add.at(diag, a, gz)
    np.add.at(diag, b, gz)

    # Convection + radiation to T_amb on both faces
    g_conv = H_EFF * area
    diag += g_conv

    rr = np.concatenate(r_list + [np.arange(n_tot, dtype=np.int32)])
    cc = np.concatenate(c_list + [np.arange(n_tot, dtype=np.int32)])
    vv = np.concatenate(val_list + [diag])
    A = sp.coo_matrix((vv, (rr, cc)), shape=(n_tot, n_tot)).tocsr()

    # Power map (W)
    p_map = dcir["p_cu"].copy()
    # Deposit ON MOSFET losses over their Drain tab (pad 2) on F.Cu
    for bname, _, _, _, heat_target in BRIDGES:
        p_loss = dcir["bridge_results"][bname]["P"]
        if heat_target == "R21_BODY":
            xs = np.linspace(X_MIN, X_MAX, w_px)
            ys = np.linspace(Y_MIN, Y_MAX, h_px)
            # R21 2512 body approx 6.3 x 3.2 mm centered at (168.15, 89.15)
            c_m = np.abs(xs - 168.15) <= 3.15
            r_m = np.abs(ys - 89.15) <= 1.60
            sub = np.ix_(r_m, c_m)
            cnt = int(r_m.sum() * c_m.sum())
            p_map[0][sub] += p_loss / cnt
        else:
            pxs = get_pad_pixels(PADS[heat_target], f_mask, b_mask, h_px, w_px)
            for l_i, r_i, c_i in pxs:
                p_map[l_i, r_i, c_i] += p_loss / len(pxs)

    rhs = np.full(n_tot, g_conv * T_AMB, dtype=np.float64)
    rhs[:n_plane] += p_map[0].ravel()
    rhs[n_plane:] += p_map[1].ravel()

    T = spla.spsolve(A, rhs).reshape((2, h_px, w_px))
    return T, p_map


def plot_results(dcir, temp, f_mask, b_mask, dx, dy):
    extent = [X_MIN, X_MAX, Y_MAX, Y_MIN]  # Top-down KiCad orientation

    # 1. DCIR Voltage & Current Density (2x2)
    fig, axes = plt.subplots(2, 2, figsize=(14, 8.2), constrained_layout=True)
    fig.suptitle(
        "GD_test_itr_3 — Coupled DCIR Analysis (2 oz Cu, 10 A Forward: /VM → Q1/Q3 → /OUTA → /OUTB → Q6/Q8 → R21 → GND)",
        fontsize=12, fontweight="bold",
    )

    for col_i, (layer, lmask) in enumerate((("F.Cu (Top)", f_mask), ("B.Cu (Bottom)", b_mask))):
        ax_v = axes[0, col_i]
        ax_v.set_facecolor("#222222")
        im_v = ax_v.imshow(dcir["v_field"][col_i], extent=extent, cmap="turbo", vmin=0.0, vmax=V_IN)
        ax_v.set_title(f"{layer} — Voltage [V]")
        ax_v.set_xlabel("X [mm]")
        ax_v.set_ylabel("Y [mm]")
        fig.colorbar(im_v, ax=ax_v, shrink=0.85, label="V")

        j_plot = np.where(lmask, dcir["j_mag"][col_i], np.nan)
        j_vmax = max(1.0, float(np.nanpercentile(j_plot, 99.7)))
        ax_j = axes[1, col_i]
        ax_j.set_facecolor("#1a1a1a")
        im_j = ax_j.imshow(j_plot, extent=extent, cmap="inferno", vmin=0.0, vmax=j_vmax)
        ax_j.set_title(f"{layer} — Current Density [A/mm²] (99.7th pct cap: {j_vmax:.1f})")
        ax_j.set_xlabel("X [mm]")
        ax_j.set_ylabel("Y [mm]")
        fig.colorbar(im_j, ax=ax_j, shrink=0.85, label="A/mm²")

        # Mark key components
        labels = [
            ("J2+/VM", 111.75, 98.15), ("J2-/GND", 111.75, 105.35),
            ("J1+/OUTA", 188.55, 95.05), ("J1-/OUTB", 188.55, 87.85),
            ("Q1", 154.97, 99.19), ("Q3", 154.85, 108.39),
            ("Q6", 172.94, 79.48), ("Q8", 172.89, 70.44),
            ("R21", 168.15, 89.15),
        ]
        for ax in (ax_v, ax_j):
            for txt, lx, ly in labels:
                ax.plot(lx, ly, "wo", markersize=3, markeredgecolor="k", markeredgewidth=0.5)
                ax.text(lx, ly - 1.5, txt, color="white", fontsize=6.5, ha="center",
                        bbox=dict(boxstyle="round,pad=0.1", fc="black", alpha=0.5, lw=0))

    dcir_png = os.path.join(OUT_DIR, "dcir_voltage_and_current.png")
    fig.savefig(dcir_png, dpi=180)
    plt.close(fig)

    # 2. Thermal Map (1x2)
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.0), constrained_layout=True)
    tmin = T_AMB
    tmax = float(temp.max())
    fig.suptitle(
        f"GD_test_itr_3 — Steady-State Thermal Map (2 oz Cu, 10 A DC, T_amb = {T_AMB:.0f} °C, Max = {tmax:.2f} °C, ΔT = {tmax - T_AMB:.2f} °C)",
        fontsize=11.5, fontweight="bold",
    )

    for col_i, (layer, lmask) in enumerate((("F.Cu (Top)", f_mask), ("B.Cu (Bottom)", b_mask))):
        ax = axes[col_i]
        im = ax.imshow(temp[col_i], extent=extent, cmap="magma", vmin=tmin, vmax=tmax)
        # Subtle copper outline contour
        ax.contour(np.linspace(X_MIN, X_MAX, lmask.shape[1]), np.linspace(Y_MIN, Y_MAX, lmask.shape[0]),
                   lmask.astype(float), levels=[0.5], colors="white", linewidths=0.25, alpha=0.35)
        ax.set_title(f"{layer} — Max: {temp[col_i].max():.2f} °C")
        ax.set_xlabel("X [mm]")
        ax.set_ylabel("Y [mm]")
        fig.colorbar(im, ax=ax, shrink=0.88, label="Temperature [°C]")

        # Mark hotspot on this layer
        r_max, c_max = np.unravel_index(np.argmax(temp[col_i]), temp[col_i].shape)
        hx = X_MIN + c_max * (BOARD_W_MM / (lmask.shape[1] - 1))
        hy = Y_MIN + r_max * (BOARD_H_MM / (lmask.shape[0] - 1))
        ax.plot(hx, hy, "c*", markersize=11, markeredgecolor="k", markeredgewidth=0.6)
        ax.text(hx, hy + 2.8, f"Max {temp[col_i].max():.1f}°C\n({hx:.1f}, {hy:.1f})",
                color="cyan", fontsize=7.5, ha="center",
                bbox=dict(boxstyle="round,pad=0.15", fc="black", alpha=0.65, lw=0))

    therm_png = os.path.join(OUT_DIR, "thermal_map.png")
    fig.savefig(therm_png, dpi=180)
    plt.close(fig)
    return dcir_png, therm_png


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    print("Parsing vias and THT pads from GD_test_itr_3.kicad_pcb...")
    vias, tht_pads = parse_vias_and_tht_pads(PCB_PATH)
    print(f"  Found {len(vias)} vias and {len(tht_pads)} THT pads.")
    vias_and_tht = vias + tht_pads

    # Try 0.15 mm raster, fallback to 0.10 mm if any net merges
    for dx_mm in (0.15, 0.10):
        print(f"\nRasterizing F.Cu & B.Cu at dx = {dx_mm:.2f} mm/px...")
        f_mask, b_mask, dx, dy, h_px, w_px = export_copper_masks(dx_mm)
        print(f"  Grid: {w_px} x {h_px} px (actual dx={dx*1e3:.4f} mm, dy={dy*1e3:.4f} mm)")
        node_id, n_cu, u_all, v_all, g_geom_all, via_edges = build_copper_graph(
            f_mask, b_mask, vias_and_tht, dx, dy, h_px, w_px
        )
        print(f"  Active Cu nodes: {n_cu}, in-plane edges: {len(u_all)}, via/THT links: {len(via_edges)}")
        print("Running pre-bridge net isolation check...")
        if check_isolation(node_id, n_cu, u_all, v_all, via_edges, f_mask, b_mask, h_px, w_px):
            print("  PASS: All 5 key nets are completely isolated prior to bridging.")
            break
    else:
        print("ERROR: Key nets still merged even at 0.10 mm/px!")
        sys.exit(2)

    # Coupled DCIR <-> Thermal iteration
    temp = np.full((2, h_px, w_px), T_AMB, dtype=np.float64)
    print("\nRunning coupled DCIR <-> Thermal iterations...")
    for it in range(1, 7):
        dcir = solve_dcir(node_id, n_cu, u_all, v_all, g_geom_all, via_edges, f_mask, b_mask, dx, dy, h_px, w_px, temp)
        temp_new, p_map = solve_thermal(f_mask, b_mask, via_edges, dx, dy, h_px, w_px, dcir)
        dt_max = float(np.max(np.abs(temp_new - temp)))
        temp = temp_new
        print(f"  Iter {it}: T_max={temp.max():.3f} C, ΔT_iter={dt_max:.4f} C, P_cu={dcir['p_cu_total']*1e3:.1f} mW, P_via={dcir['p_via_total']*1e3:.1f} mW")
        if dt_max < 0.05:
            break

    # Summary metrics
    pv = dcir["pad_v"]
    br = dcir["bridge_results"]
    dv_vm_path = pv["J2.2_VM"] - 0.5 * (pv["Q1.2_D"] + pv["Q3.2_D"])
    dv_outa_path = 0.5 * (pv["Q1.3_S"] + pv["Q3.3_S"]) - pv["J1.1_OUTA"]
    dv_outb_path = pv["J1.2_OUTB"] - 0.5 * (pv["Q6.2_D"] + pv["Q8.2_D"])
    dv_d3a_path = 0.5 * (pv["Q6.3_S"] + pv["Q8.3_S"]) - pv["R21.2_D3A"]
    dv_gnd_path = pv["R21.1_GND"] - pv["J2.1_GND"]
    v_motor = pv["J1.1_OUTA"] - pv["J1.2_OUTB"]
    v_drop_total = V_IN - v_motor
    p_mosfet_total = sum(br[k]["P"] for k in ("Q1", "Q3", "Q6", "Q8"))
    p_shunt = br["R21"]["P"]
    p_total = dcir["p_cu_total"] + dcir["p_via_total"] + p_mosfet_total + p_shunt

    r_max_f, c_max_f = np.unravel_index(np.argmax(temp[0]), temp[0].shape)
    hx_f = X_MIN + c_max_f * (BOARD_W_MM / (w_px - 1))
    hy_f = Y_MIN + r_max_f * (BOARD_H_MM / (h_px - 1))
    r_max_b, c_max_b = np.unravel_index(np.argmax(temp[1]), temp[1].shape)
    hx_b = X_MIN + c_max_b * (BOARD_W_MM / (w_px - 1))
    hy_b = Y_MIN + r_max_b * (BOARD_H_MM / (h_px - 1))

    j_f_max = float(np.max(dcir["j_mag"][0]))
    j_b_max = float(np.max(dcir["j_mag"][1]))
    j_f_999 = float(np.percentile(dcir["j_mag"][0][f_mask], 99.9))
    j_b_999 = float(np.percentile(dcir["j_mag"][1][b_mask], 99.9))

    lines = [
        "=== GD_test_itr_3 Coupled DCIR + Steady-State Thermal Summary ===",
        f"Stackup:          2 oz Cu ({T_CU*1e6:.0f} um) F.Cu / {T_FR4*1e3:.2f} mm FR-4 / 2 oz Cu ({T_CU*1e6:.0f} um) B.Cu",
        f"Grid resolution:  {w_px} x {h_px} px (dx={dx*1e3:.4f} mm, dy={dy*1e3:.4f} mm)",
        f"Operating point:  V_in={V_IN:.2f} V (J2.2 /VM), GND=0 V (J2.1), I_load={I_LOAD:.2f} A (J1.1 -> J1.2)",
        f"Ambient temp:     {T_AMB:.1f} C, h_eff={H_EFF:.1f} W/(m^2*K) per side",
        "",
        "--- KCL Conservation Check ---",
        f"I_in  (J2.2 /VM):   {dcir['i_vm_in']:.4f} A",
        f"I_out (J2.1 GND):   {dcir['i_gnd_out']:.4f} A",
        f"I(Q1) + I(Q3):      {br['Q1']['I'] + br['Q3']['I']:.4f} A  (Q1={br['Q1']['I']:.3f} A, Q3={br['Q3']['I']:.3f} A)",
        f"I(Q6) + I(Q8):      {br['Q6']['I'] + br['Q8']['I']:.4f} A  (Q6={br['Q6']['I']:.3f} A, Q8={br['Q8']['I']:.3f} A)",
        f"I(R21):             {br['R21']['I']:.4f} A",
        "",
        "--- Voltage Drops (at 10.0 A) ---",
        f"V_motor (J1.1 - J1.2): {v_motor:.4f} V  (Total board drop: {v_drop_total*1e3:.2f} mV, R_eq={v_drop_total/I_LOAD*1e3:.2f} mOhm)",
        f"  /VM Cu drop (J2.2 -> Q1/Q3 D):          {dv_vm_path*1e3:.2f} mV",
        f"  High-side A MOSFETs (Q1||Q3):           {0.5*(br['Q1']['dV']+br['Q3']['dV'])*1e3:.2f} mV",
        f"  /OUTA Cu drop (Q1/Q3 S -> J1.1):        {dv_outa_path*1e3:.2f} mV",
        f"  /OUTB Cu drop (J1.2 -> Q6/Q8 D):        {dv_outb_path*1e3:.2f} mV",
        f"  Low-side B MOSFETs (Q6||Q8):            {0.5*(br['Q6']['dV']+br['Q8']['dV'])*1e3:.2f} mV",
        f"  Net-(D3-A) Cu drop (Q6/Q8 S -> R21.2):  {dv_d3a_path*1e3:.2f} mV",
        f"  Shunt R21 (3.0 mOhm):                   {br['R21']['dV']*1e3:.2f} mV",
        f"  GND Cu drop (R21.1 -> J2.1):            {dv_gnd_path*1e3:.2f} mV",
        "",
        "--- Power Dissipation Breakdown ---",
        f"  Q1  (3.6 mOhm): {br['Q1']['P']*1e3:6.2f} mW  ({br['Q1']['I']:.3f} A)",
        f"  Q3  (3.6 mOhm): {br['Q3']['P']*1e3:6.2f} mW  ({br['Q3']['I']:.3f} A)",
        f"  Q6  (3.6 mOhm): {br['Q6']['P']*1e3:6.2f} mW  ({br['Q6']['I']:.3f} A)",
        f"  Q8  (3.6 mOhm): {br['Q8']['P']*1e3:6.2f} mW  ({br['Q8']['I']:.3f} A)",
        f"  R21 (3.0 mOhm): {p_shunt*1e3:6.2f} mW  ({br['R21']['I']:.3f} A)",
        f"  Copper planes:  {dcir['p_cu_total']*1e3:6.2f} mW",
        f"  Via barrels:    {dcir['p_via_total']*1e3:6.2f} mW",
        f"  TOTAL LOSS:     {p_total:.4f} W",
        "",
        "--- Current Density & Top Vias ---",
        f"  F.Cu J max: {j_f_max:.2f} A/mm^2  (99.9th pct: {j_f_999:.2f} A/mm^2)",
        f"  B.Cu J max: {j_b_max:.2f} A/mm^2  (99.9th pct: {j_b_999:.2f} A/mm^2)",
        "  Top 5 highest-current vias:",
    ]
    for i_v, p_v, vx, vy, vkind, vnet, vdrill in dcir["via_results"][:5]:
        lines.append(f"    {vkind:8s} net={vnet:12s} d={vdrill:.2f}mm at ({vx:.2f}, {vy:.2f}): {i_v:.3f} A ({p_v*1e3:.2f} mW)")
    lines += [
        "",
        "--- Steady-State Temperature (T_amb = 40.0 C) ---",
        f"  F.Cu Max: {temp[0].max():.2f} C (ΔT = {temp[0].max() - T_AMB:.2f} C) at ({hx_f:.2f}, {hy_f:.2f}) mm",
        f"  B.Cu Max: {temp[1].max():.2f} C (ΔT = {temp[1].max() - T_AMB:.2f} C) at ({hx_b:.2f}, {hy_b:.2f}) mm",
        f"  Board Min: {temp.min():.2f} C, Mean: {temp.mean():.2f} C",
    ]

    summary = "\n".join(lines) + "\n"
    print("\n" + summary)
    with open(os.path.join(OUT_DIR, "summary.txt"), "w", encoding="utf-8") as fh:
        fh.write(summary)

    dcir_png, therm_png = plot_results(dcir, temp, f_mask, b_mask, dx, dy)
    print(f"Saved plots:\n  {dcir_png}\n  {therm_png}")


if __name__ == "__main__":
    main()
