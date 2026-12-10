# acs-fw

## Testplan Deliverables

1. Unit testing (more details on individual issues)
   - MECO transition will have several HIL runs and pressure cooker runs.
   - MPC will match source of truth exactly for a wide range of inputs on a single step. Additionally, MPC will be run against summer data and each timestep will be assessed, ensuring that the commanded fin angle and output is correct for its state.
   - Servo driver will turn the servo to the requested position
   - Encoder driver will accurately read shaft position
   - Encoder check will detect an incorrect shaft position out of any of the three shafts
   - Fault handler will correct all fins to the same position
   - Logging will give data on all stated fields
   - GPIO pin will be toggled during the 20Hz control loop and watched on an oscilloscope to ensure that the 20Hz deadline is being met and not overrun with computation time

3. Full system HIL testing
   - Video with fins toggling integrated in the vehicle working with past flight data injection. 
   - Each run will have:
       - Expected MECO period and active ACS period (1 sec after MECO)
       - Expected fin angle cmd and fin angle profile
       - Expected EKF data, raw data
   - Fault injection
       - Decoupling motor from encoder mid-flight to simulate mechanical failure, ACS will stop

## Questions to answer

 - write out worst case fault tolerance; fin stuck at an angle, do we correct to that angle? fully explain

## Block Diagram Link

https://lucid.app/lucidchart/9d4fdc42-3dff-42b3-be4f-707cf234e2de/edit?viewport_loc=-1028%2C-48%2C3330%2C1967%2C0_0&invitationId=inv_dc4200bf-fd9b-4b88-8f4d-4666297820d0

## Development Workflow

### Creating a Github Issue, branch, and developing on it
Issues

New issue

Add title

Assign yourself or whoever

Create

Create a branch

Copy branch name

Go to repo in terminal

`git switch main`

`git branch` - this is just a check, should return main

`git pull` - this updates with the branch you just made

`git switch <branch-name>`

`git branch` - this is just a check, should return the branch you are developing on

Once you have changes you want to push to the branch, 

`git add .`

`git commit -m “<msg>”`

`git push`


  
