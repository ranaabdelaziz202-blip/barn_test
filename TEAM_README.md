# BARN Challenge — MPC Controller

## What was changed from original repo
- `run.py`: Section 1 replaced with MPC launch + goal params
- `Singularityfile.def`: added casadi to pip install
- `entrypoint.sh`: fixed argument quoting
- `singularity_run.sh`: fixed argument quoting
- `mpc_controller/`: new ROS package with MPC node

## Setup (from scratch)

### 1. Clone
```bash
git clone https://github.com/YOUR_USERNAME/barn-challenge-mpc.git
cd barn-challenge-mpc
```

### 2. Download BARN dataset
```bash
wget https://people.cs.gmu.edu/~xiao/Research/BARN/BARN_dataset.zip
unzip BARN_dataset.zip
```

### 3. Build Singularity container (takes ~20 min, needs sudo)
```bash
sudo singularity build barn_challenge.sif Singularityfile.def
```

### 4. Test single world
```bash
./singularity_run.sh barn_challenge.sif python3 run.py --world_idx 0
```

### 5. Run full test suite (takes ~3 hours)
```bash
./singularity_run.sh barn_challenge.sif bash test.sh
./singularity_run.sh barn_challenge.sif python3 report_test.py --out_path out.txt
```

## Results
- Avg Metric: 0.3725 (DWA baseline: 0.1693)
- Avg Success: 75.4%
- Avg Time: 11.6s
