# PEGASIS vs LEACH – Wireless Sensor Network Simulation

## Overview
This project presents a set of **Wireless Sensor Network (WSN) simulations** designed to compare two well-known energy-efficient routing protocols: **PEGASIS** (chain-based) and **LEACH** (cluster-based). The goal is to analyze their behavior, energy consumption, and network lifetime under different environmental and energy conditions, using both **NS-3 simulations** and a **Python-based visualization tool**.

---

## Simulation Setup
The simulations model a typical WSN scenario with the following characteristics:

- **100 sensor nodes** randomly deployed in a 2D field  
- **1 Base Station** responsible for data collection  
- **512-byte data packets** transmitted periodically  
- **Energy-aware radio model** to track transmission and reception costs  
- Performance metrics focused on **energy efficiency** and **network lifetime**

---

## Simulation Scenarios

### Scenario 1: High-Energy, Large-Scale Network
- Initial energy: **2 Joules per node**
- Area size: **500 × 500 meters**
- Simulation time: **50,000 seconds**

**Results:**
- PEGASIS and LEACH showed nearly identical performance  
- ~**99.3% energy efficiency** for both protocols  
- **No node deaths** during the simulation  

This scenario demonstrates that when energy resources are abundant, protocol differences have minimal impact.

---

### Scenario 2: Low-Energy, Dense Network
- Initial energy: **0.5 Joules per node**
- Area size: **100 × 100 meters**

**Results:**
- PEGASIS clearly outperformed LEACH  
- **Network lifetime**:
  - PEGASIS: **1,068 rounds**
  - LEACH: **609 rounds**  
  → PEGASIS achieved a **75% longer lifetime**
- **Energy efficiency**:
  - PEGASIS: **1,711 packets/J**
  - LEACH: **759 packets/J**  
  → PEGASIS was **2.25× more efficient**
- **Energy consumption per round**:
  - PEGASIS consumed **43% less energy** than LEACH

This scenario highlights PEGASIS’s advantage in energy-constrained environments.

---

## Visualization Program: `pegasis_leach_visualization.py`

This Python program simulates and visually demonstrates the behavior of **PEGASIS and LEACH** in a Wireless Sensor Network. It deploys sensor nodes in a 2D area, applies a **first-order radio energy model**, and simulates data transmission to a central base station over multiple rounds.

- **PEGASIS** is modeled using a chain-based routing approach with a rotating leader node.
- **LEACH** is modeled using dynamic clustering with periodically elected cluster heads.
- The program provides:
  - Animated visualizations of routing behavior  
  - Real-time node energy levels and node death events  
  - A quantitative comparison of total remaining energy between both protocols  

This tool is intended for **educational, analytical, and demonstration purposes**, making protocol behavior and energy dynamics easy to understand visually.

---

## Conclusion
When energy is plentiful, PEGASIS and LEACH perform similarly. However, under realistic energy constraints, **PEGASIS consistently delivers superior energy efficiency and longer network lifetime**, making it more suitable for long-lived and energy-sensitive WSN deployments.
