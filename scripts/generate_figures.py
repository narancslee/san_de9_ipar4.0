#!/usr/bin/env python3
"""A san_de9_ipar4 mérési eredményeinek 300 DPI-s ábrázolása."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use('Agg')
import matplotlib.patches as patches
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parent.parent
RESULTS_DIR = ROOT / 'results'
FIGURES_DIR = ROOT / 'docs' / 'figures'

STATE_ORDER = [
    'IDLE',
    'NAVIGATING',
    'AVOIDING_SLOWDOWN',
    'OBSTACLE_HOLD',
    'OPERATOR_PAUSED',
    'SAFETY_FAULT',
    'MISSION_COMPLETE',
]
STATE_TO_INT = {s: i for i, s in enumerate(STATE_ORDER)}
STATE_COLORS = {
    'IDLE': '#6c757d',
    'NAVIGATING': '#1f77b4',
    'AVOIDING_SLOWDOWN': '#ff7f0e',
    'OBSTACLE_HOLD': '#d62728',
    'OPERATOR_PAUSED': '#8e24aa',
    'SAFETY_FAULT': '#8b0000',
    'MISSION_COMPLETE': '#2ca02c',
}

plt.rcParams.update({
    'font.family': 'DejaVu Serif',
    'font.size': 10,
    'axes.titlesize': 11,
    'axes.labelsize': 10,
    'legend.fontsize': 8.5,
    'xtick.labelsize': 9,
    'ytick.labelsize': 9,
    'figure.dpi': 300,
    'savefig.dpi': 300,
    'axes.grid': True,
    'grid.alpha': 0.3,
    'grid.linestyle': '--',
})


def load_csv(name: str) -> Dict[str, List]:
    """Load scenario CSV into typed column lists."""
    path = RESULTS_DIR / f'{name}.csv'
    cols: Dict[str, List] = {}
    with path.open('r', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        for row in reader:
            for k, v in row.items():
                cols.setdefault(k, [])
                if k in ('state', 'reason', 'operator_cmd'):
                    cols[k].append(v)
                elif v == '':
                    cols[k].append(np.nan)
                else:
                    cols[k].append(float(v))
    return cols


def draw_box(ax, x, y, w, h, title, subtitle, facecolor, edgecolor='#1b365d', lw=1.6):
    box = FancyBboxPatch(
        (x, y), w, h,
        boxstyle='round,pad=0.02,rounding_size=0.03',
        facecolor=facecolor, edgecolor=edgecolor, linewidth=lw, zorder=3,
    )
    ax.add_patch(box)
    ax.text(
        x + w / 2, y + h * 0.66, title,
        ha='center', va='center', fontsize=10.5, fontweight='bold',
        color='#111111', zorder=4,
    )
    ax.text(
        x + w / 2, y + h * 0.30, subtitle,
        ha='center', va='center', fontsize=8.3,
        color='#333333', zorder=4,
    )


def draw_arrow(ax, x1, y1, x2, y2, label='', rad=0.0, color='#1b365d', lx_off=0.0, ly_off=0.0):
    arrow = FancyArrowPatch(
        (x1, y1), (x2, y2),
        connectionstyle=f'arc3,rad={rad}',
        arrowstyle='-|>,head_length=7,head_width=4',
        color=color, linewidth=1.5, zorder=4,
    )
    ax.add_patch(arrow)
    if label:
        mx = (x1 + x2) / 2 + lx_off
        my = (y1 + y2) / 2 + ly_off
        ax.text(
            mx, my, label,
            ha='center', va='center', fontsize=8.2,
            bbox=dict(boxstyle='round,pad=0.22', facecolor='white', edgecolor='#cccccc', alpha=0.95),
            zorder=5,
        )


def fig1_architecture() -> None:
    """Create system architecture and ROS 2 pub-sub dataflow diagram."""
    fig, ax = plt.subplots(figsize=(11.5, 5.8))
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 6.4)
    ax.axis('off')

    # System boundary
    boundary = FancyBboxPatch(
        (0.25, 0.35), 11.5, 5.45,
        boxstyle='round,pad=0.05,rounding_size=0.08',
        facecolor='#f8fafc', edgecolor='#4a6fa5', linewidth=1.4, linestyle='--', zorder=1,
    )
    ax.add_patch(boundary)
    ax.text(
        0.5, 5.58,
        'Rendszerhatár: san_de9_ipar4 Kiberfizikai Intralogisztikai AGV-Cella (ROS 2 Humble, 20 Hz)',
        fontsize=10.5, fontweight='bold', color='#1b365d', ha='left', va='center',
    )

    # Nodes
    draw_box(
        ax, 0.65, 2.75, 2.95, 2.05,
        'agv_simulator',
        '20 Hz kinematika + Gauss-zaj\n(σ_odom=0,008 m, σ_obs=0,015 m)\nAkadály-ablak & hibainjektálás',
        '#dceeff',
    )
    draw_box(
        ax, 4.55, 2.75, 3.05, 2.05,
        'agv_controller',
        '20 Hz szabályozási ciklus\nKétzónás védelem + hiszterézis\nWatchdog (> 0,35 s) & operátor',
        '#e6f4ea',
    )
    draw_box(
        ax, 8.55, 2.75, 2.85, 2.05,
        'cell_supervisor',
        'End-to-end késleltetés (avg/max)\nÁllapotváltás-számláló\nCella-telemetria aggregálás',
        '#fff3cd',
    )

    # ROS-independent core layer
    draw_box(
        ax, 2.25, 0.72, 7.55, 1.15,
        'core_logic.py (ROS-független determinisztikus mag)',
        'AGVControllerCore  |  AGVSimulatorCore  |  CellSupervisorCore  |  pytest + run_campaign.py',
        '#ede7f6', edgecolor='#5e35b1',
    )

    # Pub-Sub arrows
    draw_arrow(
        ax, 3.62, 4.35, 4.53, 4.35,
        '/odom\n(Odometry, 20 Hz)', ly_off=0.35, color='#1565c0',
    )
    draw_arrow(
        ax, 3.62, 3.60, 4.53, 3.60,
        '/obstacle_distance\n(Float32, 20 Hz)', ly_off=0.25, color='#ef6c00',
    )
    draw_arrow(
        ax, 4.53, 3.00, 3.62, 3.00,
        '/cmd_vel\n(Twist, 20 Hz)', ly_off=-0.38, color='#2e7d32',
    )
    draw_arrow(
        ax, 7.62, 3.85, 8.53, 3.85,
        '/agv/control_decision\n(String JSON, 20 Hz)', ly_off=0.45, color='#6a1b9a',
    )
    draw_arrow(
        ax, 9.97, 4.82, 9.97, 5.42,
        '/agv/cell_telemetry (JSON)', lx_off=-0.1, ly_off=0.05, color='#b26a00',
    )
    draw_arrow(
        ax, 6.07, 5.42, 6.07, 4.82,
        '/agv/operator_cmd\n(PAUSE | RESUME | RESET_FAULT)', lx_off=0.0, ly_off=0.10, color='#8e24aa',
    )

    # Core links (dashed)
    for cx in (2.15, 6.07, 9.97):
        ax.plot([cx, cx], [2.75, 1.89], linestyle=':', color='#5e35b1', linewidth=1.4, zorder=2)

    ax.set_title(
        '1. ábra: A san_de9_ipar4 rendszer architektúrája és ROS 2 publikáló-feliratkozó adatfolyama',
        fontsize=11.5, fontweight='bold', pad=8,
    )
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / 'fig1_architecture.png', bbox_inches='tight')
    plt.close(fig)


def fig2_state_machine() -> None:
    """Create discrete finite state machine diagram."""
    fig, ax = plt.subplots(figsize=(11.2, 6.0))
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 6.6)
    ax.axis('off')

    nodes = {
        'IDLE': (0.4, 4.6, 2.1, 1.05, '#eceff1', '#455a64', 'v = 0,0 m/s\nSzenzorokra vár'),
        'NAVIGATING': (4.3, 4.6, 2.7, 1.05, '#dceeff', '#1565c0', 'v = kp·e (≤ 1,0 m/s)\nÁllomáskövetés'),
        'MISSION_COMPLETE': (9.0, 4.6, 2.5, 1.05, '#e6f4ea', '#2e7d32', 'v = 0,0 m/s\nMinden állomás kész'),
        'OPERATOR_PAUSED': (0.4, 2.2, 2.4, 1.05, '#f3e5f5', '#7b1fa2', 'v = 0,0 m/s\nOperátori PAUSE'),
        'AVOIDING_SLOWDOWN': (3.9, 2.2, 2.9, 1.05, '#fff3e0', '#e65100', 'v ≤ 0,35 m/s\nd ≤ 1,60 m (h=0,09 m)'),
        'OBSTACLE_HOLD': (8.2, 2.2, 2.8, 1.05, '#ffebee', '#c62828', 'v = 0,0 m/s\nd ≤ 0,75 m (h=0,09 m)'),
        'SAFETY_FAULT': (4.2, 0.2, 3.4, 1.05, '#f8d7da', '#7f0000', 'v = 0,0 m/s (fail-closed)\nWatchdog > 0,35 s | RESET_FAULT'),
    }

    for name, (x, y, w, h, fc, ec, sub) in nodes.items():
        draw_box(ax, x, y, w, h, name, sub, fc, edgecolor=ec, lw=1.8)

    # Transitions
    draw_arrow(ax, 2.52, 5.12, 4.28, 5.12, 'Szenzorok OK', ly_off=0.25)
    draw_arrow(ax, 7.02, 5.12, 8.98, 5.12, 'Utolsó állomás\nelérve', ly_off=0.32, color='#2e7d32')

    # Operator pause/resume
    draw_arrow(ax, 4.28, 4.75, 2.4, 3.28, 'PAUSE', rad=0.14, lx_off=-0.45, color='#7b1fa2')
    draw_arrow(ax, 2.8, 3.28, 4.5, 4.58, 'RESUME', rad=0.14, lx_off=0.35, color='#1565c0')

    # Safety zones with hysteresis
    draw_arrow(ax, 5.15, 4.58, 4.8, 3.28, 'd ≤ 1,60 m', rad=0.12, lx_off=-0.55, color='#e65100')
    draw_arrow(ax, 5.35, 3.28, 5.7, 4.58, 'd > 1,69 m', rad=0.12, lx_off=0.55, color='#1565c0')

    draw_arrow(ax, 6.82, 2.92, 8.18, 2.92, 'd ≤ 0,75 m', ly_off=0.25, color='#c62828')
    draw_arrow(ax, 8.18, 2.42, 6.82, 2.42, 'd > 0,84 m', ly_off=-0.26, color='#e65100')

    draw_arrow(ax, 9.4, 3.28, 6.8, 4.58, 'Akadály megszűnt\n(d > 1,69 m)', rad=-0.16, lx_off=0.80, ly_off=0.05, color='#1565c0')

    # Watchdog & RESET_FAULT
    draw_arrow(ax, 1.8, 2.18, 4.18, 0.85, 'age > 0,35 s', lx_off=-0.65, color='#7f0000')
    draw_arrow(ax, 5.2, 2.18, 5.45, 1.28, 'age > 0,35 s', lx_off=-0.65, color='#7f0000')
    draw_arrow(ax, 9.2, 2.18, 7.62, 0.85, 'age > 0,35 s', lx_off=0.65, color='#7f0000')
    draw_arrow(
        ax, 6.4, 1.28, 6.45, 4.58,
        'RESET_FAULT\n(friss szenzorral)',
        rad=-0.18, lx_off=0.95, ly_off=-0.55, color='#2e7d32',
    )

    ax.set_title(
        '2. ábra: A san_de9_ipar4 AGV-vezérlő diszkrét állapotgépe és biztonsági átmenetei',
        fontsize=11.5, fontweight='bold', pad=8,
    )
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / 'fig2_state_machine.png', bbox_inches='tight')
    plt.close(fig)


def fig3_scenario1_normal() -> None:
    """Plot Scenario 1: Normal multi-station mission."""
    d = load_csv('scenario_1_normal_mission')
    t = np.array(d['time_s'])
    pos = np.array(d['true_position_m'])
    odom = np.array(d['odom_position_m'])
    vel = np.array(d['cmd_vel_mps'])
    lat = np.array(d['latency_ms'])
    states = [STATE_TO_INT[s] for s in d['state']]

    fig, axes = plt.subplots(3, 1, figsize=(10.2, 7.6), sharex=True)

    # Position
    axes[0].plot(t, pos, label='Valós pozíció [m]', color='#1565c0', lw=2.0)
    axes[0].plot(t, odom, label='Zajos /odom mérés [m]', color='#64b5f6', lw=0.9, alpha=0.7)
    for st in (2.5, 5.5, 8.0):
        axes[0].axhline(st, color='#2e7d32', linestyle=':', lw=1.2)
        axes[0].text(0.25, st + 0.16, f'Állomás: {st:.1f} m', fontsize=8.3, color='#2e7d32')
    axes[0].set_ylabel('Pozíció [m]')
    axes[0].set_title('1. forgatókönyv: Normál többállomásos intralogisztikai küldetés ([2,5; 5,5; 8,0] m)')
    axes[0].legend(loc='lower right')

    # Velocity
    axes[1].plot(t, vel, label='Parancsolt sebesség (/cmd_vel)', color='#2e7d32', lw=1.8)
    axes[1].axhline(1.0, color='#666666', linestyle='--', lw=1.0, label='Max. sebesség (1,0 m/s)')
    axes[1].set_ylabel('Sebesség [m/s]')
    axes[1].set_ylim(-0.08, 1.18)
    axes[1].legend(loc='upper right')

    # State + latency
    ax2_r = axes[2].twinx()
    axes[2].step(t, states, where='post', color='#4527a0', lw=2.0, label='AGV állapot')
    axes[2].set_yticks(range(len(STATE_ORDER)))
    axes[2].set_yticklabels(STATE_ORDER, fontsize=7.8)
    axes[2].set_ylabel('Diszkrét állapot')
    axes[2].set_xlabel('Szimulációs idő [s]')

    ax2_r.plot(t, lat, color='#e65100', lw=1.0, alpha=0.8, label='End-to-end késleltetés [ms]')
    ax2_r.set_ylabel('Késleltetés [ms]', color='#e65100')
    ax2_r.tick_params(axis='y', labelcolor='#e65100')
    ax2_r.grid(False)

    lines1, labels1 = axes[2].get_legend_handles_labels()
    lines2, labels2 = ax2_r.get_legend_handles_labels()
    axes[2].legend(lines1 + lines2, labels1 + labels2, loc='center right')

    fig.tight_layout()
    fig.savefig(FIGURES_DIR / 'fig3_scenario1_normal.png', bbox_inches='tight')
    plt.close(fig)


def fig4_scenario2_obstacle() -> None:
    """Plot Scenario 2: Two-zone obstacle avoidance and hold."""
    d = load_csv('scenario_2_obstacle_avoidance')
    t = np.array(d['time_s'])
    pos = np.array(d['true_position_m'])
    obs = np.array(d['obstacle_distance_m'])
    vel = np.array(d['cmd_vel_mps'])
    states = [STATE_TO_INT[s] for s in d['state']]

    fig, axes = plt.subplots(4, 1, figsize=(10.2, 9.2), sharex=True)

    # Shaded obstacle window [2.5, 10.5] s
    for ax in axes:
        ax.axvspan(2.5, 10.5, color='#ffebee', alpha=0.55, zorder=0)

    axes[0].plot(t, pos, color='#1565c0', lw=2.0, label='AGV valós pozíció [m]')
    axes[0].axhline(4.6, color='#c62828', linestyle='--', lw=1.3, label='Akadály pozíció (4,6 m)')
    for st in (2.5, 5.5, 8.0):
        axes[0].axhline(st, color='#2e7d32', linestyle=':', lw=1.0)
    axes[0].set_ylabel('Pozíció [m]')
    axes[0].set_title('2. forgatókönyv: Kétzónás akadályvédelem (akadály x = 4,6 m, t ∈ [2,5; 10,5] s)')
    axes[0].legend(loc='lower right')

    axes[1].plot(t, np.minimum(obs, 5.0), color='#ef6c00', lw=1.8, label='Mért akadálytávolság (5 m-nél levágva)')
    axes[1].axhline(1.60, color='#ff8f00', linestyle='--', lw=1.3, label='Lassítási zóna (1,60 m)')
    axes[1].axhline(0.75, color='#c62828', linestyle='--', lw=1.3, label='Vészmegállási zóna (0,75 m)')
    axes[1].set_ylabel('Távolság [m]')
    axes[1].set_ylim(0.0, 5.2)
    axes[1].legend(loc='upper right')

    axes[2].plot(t, vel, color='#2e7d32', lw=1.8, label='Parancsolt sebesség (/cmd_vel)')
    axes[2].axhline(0.35, color='#ff8f00', linestyle=':', lw=1.2, label='Lassítási korlát (0,35 m/s)')
    axes[2].set_ylabel('Sebesség [m/s]')
    axes[2].set_ylim(-0.08, 1.15)
    axes[2].legend(loc='upper right')

    axes[3].step(t, states, where='post', color='#4527a0', lw=2.0, label='Diszkrét állapot')
    axes[3].set_yticks(range(len(STATE_ORDER)))
    axes[3].set_yticklabels(STATE_ORDER, fontsize=7.8)
    axes[3].set_ylabel('Állapot')
    axes[3].set_xlabel('Szimulációs idő [s]')
    axes[3].legend(loc='lower right')

    fig.tight_layout()
    fig.savefig(FIGURES_DIR / 'fig4_scenario2_obstacle.png', bbox_inches='tight')
    plt.close(fig)


def fig5_scenario3_fault() -> None:
    """Plot Scenario 3: Sensor fault injection and watchdog trip."""
    d = load_csv('scenario_3_sensor_fault_injection')
    t = np.array(d['time_s'])
    pos = np.array(d['true_position_m'])
    vel = np.array(d['cmd_vel_mps'])
    odom_age = np.array(d['odom_age_s'])
    obs_age = np.array(d['obstacle_age_s'])
    states = [STATE_TO_INT[s] for s in d['state']]

    fig, axes = plt.subplots(3, 1, figsize=(10.2, 7.6), sharex=True)

    for ax in axes:
        ax.axvline(3.0, color='#e65100', linestyle='--', lw=1.3)
        ax.axvline(3.35, color='#8b0000', linestyle='-', lw=1.4)

    ax0_r = axes[0].twinx()
    l1 = axes[0].plot(t, pos, color='#1565c0', lw=2.0, label='Valós pozíció [m]')
    l2 = ax0_r.plot(t, vel, color='#2e7d32', lw=1.8, linestyle='-', label='Parancsolt sebesség [m/s]')
    axes[0].set_ylabel('Pozíció [m]', color='#1565c0')
    ax0_r.set_ylabel('Sebesség [m/s]', color='#2e7d32')
    ax0_r.set_ylim(-0.08, 1.18)
    ax0_r.grid(False)
    axes[0].set_title('3. forgatókönyv: Szenzor-hibainjektálás (t = 3,0 s) és watchdog leállás (t = 3,35 s)')
    axes[0].text(3.03, 0.25, 'Hiba kezdete\n(3,00 s)', fontsize=8.2, color='#e65100')
    axes[0].text(3.39, 1.65, 'Watchdog leállás\n(3,35 s)', fontsize=8.2, color='#8b0000')
    lines = l1 + l2
    axes[0].legend(lines, [l.get_label() for l in lines], loc='upper left')

    axes[1].plot(t, np.minimum(obs_age, 1.5), color='#c62828', lw=2.0, label='obstacle_age_s (1,5 s-nél levágva)')
    axes[1].plot(t, odom_age, color='#1565c0', lw=1.4, label='odom_age_s')
    axes[1].axhline(0.35, color='#8b0000', linestyle=':', lw=1.4, label='Watchdog küszöb (0,35 s)')
    axes[1].set_ylabel('Szenzor-kor [s]')
    axes[1].set_ylim(-0.05, 1.6)
    axes[1].legend(loc='upper left')

    axes[2].step(t, states, where='post', color='#8b0000', lw=2.2, label='Diszkrét állapot')
    axes[2].set_yticks(range(len(STATE_ORDER)))
    axes[2].set_yticklabels(STATE_ORDER, fontsize=7.8)
    axes[2].set_ylabel('Állapot')
    axes[2].set_xlabel('Szimulációs idő [s]')
    axes[2].legend(loc='lower right')

    fig.tight_layout()
    fig.savefig(FIGURES_DIR / 'fig5_scenario3_fault.png', bbox_inches='tight')
    plt.close(fig)


def fig6_latency_comparison() -> None:
    """Compare end-to-end latency distributions across all three scenarios."""
    with (RESULTS_DIR / 'summary.json').open('r', encoding='utf-8') as f:
        summary = json.load(f)['scenarios']

    names = [
        'scenario_1_normal_mission',
        'scenario_2_obstacle_avoidance',
        'scenario_3_sensor_fault_injection',
        'scenario_4_operator_pause_and_fault_reset',
    ]
    labels = [
        '1. Normál\nküldetés',
        '2. Akadály-\nvédelem',
        '3. Hiba-\ninjektálás',
        '4. Operátor\n& reset',
    ]
    avgs = [summary[n]['avg_latency_ms'] for n in names]
    p95s = [summary[n]['p95_latency_ms'] for n in names]
    maxs = [summary[n]['max_latency_ms'] for n in names]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 4.4))

    # Left: grouped bar chart
    x = np.arange(len(labels))
    width = 0.25
    b1 = ax1.bar(x - width, avgs, width, label='Átlag [ms]', color='#1565c0')
    b2 = ax1.bar(x, p95s, width, label='P95 [ms]', color='#ff8f00')
    b3 = ax1.bar(x + width, maxs, width, label='Maximum [ms]', color='#c62828')

    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax1.text(
                bar.get_x() + bar.get_width() / 2,
                h + 0.008,
                f'{h:.3f}',
                ha='center', va='bottom', fontsize=7.8,
            )

    ax1.set_xticks(x)
    ax1.set_xticklabels(labels)
    ax1.set_ylabel('End-to-end késleltetés [ms]')
    ax1.set_title('Késleltetési mutatók forgatókönyvenként')
    ax1.set_ylim(0, max(maxs) * 1.25)
    ax1.legend(loc='upper right')

    # Right: time-series overlay
    colors = ['#1565c0', '#2e7d32', '#c62828', '#7b1fa2']
    short_labels = ['1. Normál', '2. Akadályvédelem', '3. Hibainjektálás', '4. Operátor & reset']
    for name, col, lbl in zip(names, colors, short_labels):
        d = load_csv(name)
        ax2.plot(d['time_s'], d['latency_ms'], lw=1.1, alpha=0.85, color=col, label=lbl)

    ax2.set_xlabel('Szimulációs idő [s]')
    ax2.set_ylabel('Ciklus-késleltetés [ms]')
    ax2.set_title('Késleltetés idősora (50 ms cikluskeret < 1%-a)')
    ax2.legend(loc='upper right')

    fig.suptitle(
        '6. ábra: End-to-end feldolgozási késleltetés elemzése 20 Hz-es üzemmódban',
        fontsize=11.5, fontweight='bold', y=1.02,
    )
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / 'fig6_latency_comparison.png', bbox_inches='tight')
    plt.close(fig)


def fig7_scenario4_operator() -> None:
    """Plot Scenario 4: Operator PAUSE/RESUME and fail-closed fault RESET_FAULT."""
    d = load_csv('scenario_4_operator_pause_and_fault_reset')
    t = np.array(d['time_s'])
    pos = np.array(d['true_position_m'])
    vel = np.array(d['cmd_vel_mps'])
    obs_age = np.array(d['obstacle_age_s'])
    states = [STATE_TO_INT[s] for s in d['state']]

    fig, axes = plt.subplots(3, 1, figsize=(10.4, 7.8), sharex=True)

    for ax in axes:
        ax.axvspan(2.0, 3.5, color='#f3e5f5', alpha=0.6, zorder=0)
        ax.axvspan(5.0, 6.5, color='#ffebee', alpha=0.6, zorder=0)
        ax.axvline(6.0, color='#c62828', linestyle=':', lw=1.2)
        ax.axvline(7.5, color='#2e7d32', linestyle='--', lw=1.4)

    ax0_r = axes[0].twinx()
    l1 = axes[0].plot(t, pos, color='#1565c0', lw=2.0, label='Valós pozíció [m]')
    l2 = ax0_r.plot(t, vel, color='#2e7d32', lw=1.7, label='Parancsolt sebesség [m/s]')
    axes[0].set_ylabel('Pozíció [m]', color='#1565c0')
    ax0_r.set_ylabel('Sebesség [m/s]', color='#2e7d32')
    ax0_r.set_ylim(-0.08, 1.18)
    ax0_r.grid(False)
    axes[0].set_title(
        '4. forgatókönyv: Operátori PAUSE/RESUME, hibainjektálás és feltételes RESET_FAULT'
    )
    axes[0].text(2.05, 6.8, 'PAUSE\n[2,0–3,5 s]', fontsize=8.0, color='#7b1fa2')
    axes[0].text(5.05, 6.8, 'Hiba\n[5,0–6,5 s]', fontsize=8.0, color='#c62828')
    axes[0].text(7.6, 6.8, 'RESET_FAULT\nelfogadva (7,5 s)', fontsize=8.0, color='#2e7d32')
    lines = l1 + l2
    axes[0].legend(lines, [l.get_label() for l in lines], loc='lower right')

    axes[1].plot(t, np.minimum(obs_age, 1.6), color='#c62828', lw=1.9, label='obstacle_age_s')
    axes[1].axhline(0.35, color='#8b0000', linestyle=':', lw=1.3, label='Watchdog küszöb (0,35 s)')
    axes[1].set_ylabel('Szenzor-kor [s]')
    axes[1].legend(loc='upper right')

    axes[2].step(t, states, where='post', color='#4527a0', lw=2.0, label='Diszkrét állapot')
    axes[2].set_yticks(range(len(STATE_ORDER)))
    axes[2].set_yticklabels(STATE_ORDER, fontsize=7.6)
    axes[2].set_ylabel('Állapot')
    axes[2].set_xlabel('Szimulációs idő [s]')
    axes[2].legend(loc='lower right')

    fig.tight_layout()
    fig.savefig(FIGURES_DIR / 'fig7_scenario4_operator.png', bbox_inches='tight')
    plt.close(fig)


def main() -> None:
    FIGURES_DIR.mkdir(parents=True, exist_ok=True)
    fig1_architecture()
    fig2_state_machine()
    fig3_scenario1_normal()
    fig4_scenario2_obstacle()
    fig5_scenario3_fault()
    fig6_latency_comparison()
    fig7_scenario4_operator()
    print(f'All 7 figures generated in {FIGURES_DIR}')


if __name__ == '__main__':
    main()
