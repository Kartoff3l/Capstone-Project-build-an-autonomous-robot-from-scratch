# Capstone-Project-build-an-autonomous-robot-from-scratch
A small simulation in which a delivery robot must get from a start S to a goal G in a building. It knows the walls but not the obstacles: every run places random obstacles from a seed, and the robot only learns about them through its own sensor. 
## Setup

### Requirements
- **Python 3.13**

### 1. Clone the repository
```bash
git clone <your-repo-url>
cd <your-repo-folder>
```
### 2. Create and activate a virtual environment
- Windows(PowerShell):
```PowerShell
py -3.13 -m venv .venv
.venv\Scripts\Activate.ps1
```
- macOS/Linux:
```Bash
python3.13 -m venv .venv
source .venv/bin/activate
```
### 3. Install dependencies
```Bash
pip install -r requirements.txt
```
*(Note: Replace `<your-repo-url>`, `<your-repo-folder>`, and `main.py` with your actual repo and entry file names.)*

### For checking if the pygame is installed
```uv run -m pygame```
-This will **result in an error** (the test expects an exit code of`1`), but the output will show that `pygame` is installed.
