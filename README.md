# Installation Instructions

1. Download the code
```
git clone https://gitlab.com/utahstate/droge-robotics/sandbox/josh-taggart/simple_gtg_sim.git
```
2. Create Python virtual environment
```
cd simple_gtg_sim
python -m venv venv
```
3. Activate virtual environment
```
. ./venv/bin/activate
```
4. Install dependencies
    * simple_gtg_sim depends on matplotlib and numpy. To install them both, enter the following command:
```
pip install matplotlib
```
5. Run sample code
```
python3 ./src/sim_test.py
```