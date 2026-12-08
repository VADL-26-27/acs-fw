# acs-fw

## Testplan Desliverables

1. Unit testing (not integrated, individual tests making sure things work independently)
   - MECO transition will have several HIL runs. Will validate backup altitude trigger with pressure testing (accel is always 0)
   - MPC will match source of truth exactly for a wide range of inputs
   - Servo driver will turn the servo to the requested position
   - Encoder driver will accurately read shaft position
   - Encoder check will detect an incorrect shaft position out of any of the three shafts
   - Fault handler will correct all fins to the same position
   - Logging will give data on all stated fields

3. Full system HIL testing
   - Video with fins toggling integrated in the vehicle working with past flight data injection. 
   - Each run will have:
       - Expected MECO period and active ACS period (1 sec after MECO)
       - Expected fin angle cmd and fin angle profile
       - Expected EKF data, raw data

## Questions to answer

 - MECO transition?
 - update vn config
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


  
