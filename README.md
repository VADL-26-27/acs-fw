# acs-fw

## Testplan Desliverables
1. Unit testing (not integrated, individual tests making sure things work independently)
   - Servo actuation and load testing
   - Encoder testing
   - Power supply testing (buck for electronics and for servo)
   - IMU reading
   - Data logging
2. Pressure cooker testing
3. HIL Testing
   - Video with fins toggling integrated in the vehicle working with past flight data injection (if possible use JSBSim)

## Questions to answer

 - MECO transition?
 - update vn config
 - write out worst case fault tolerance; fin stuck at an angle, do we correct to that angle? fully explain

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


  
