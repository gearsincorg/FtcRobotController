// Standard routes for the playbook moves (tools/planner/moves.js): routes[to][from] and park[at][from] =
// {h: heading deg, via: [[x, y]...], mx: speed cap in/s}.  Written by Stinger (Save as standard route); commit it.
window.PLAN_ROUTES = {
  "routes": {
    "betterShot": {
      "gardenStart": {"h":180,"via":[[28.5,14]]}
    },
    "flowerLane": {
      "allianceWall": {"h":90,"via":[[29.5,89.5]]},
      "corner": {"h":-180}
    },
    "gardenClose": {
      "gardenStart": {"h":270,"via":[[23.5,14],[19,13.5]]}
    },
    "gardenCorner": {
      "gardenClose": {"h":-90,"mx":40},
      "tiltCheck": {"h":-90,"via":[[8.5,15]],"mx":40}
    },
    "leftStage": {
      "betterShot": {"h":180,"via":[[23,40],[26,48]],"mx":40},
      "gardenLane": {"h":180,"via":[[30,48]],"mx":40},
      "tiltCheck": {"h":180,"via":[[24,48]],"mx":40}
    },
    "loadingShot1": {
      "loadingStart": {"h":90}
    },
    "parkRight": {
      "allianceWall": {"h":-180}
    },
    "tiltCheck": {
      "flowerLane": {"h":-90,"via":[[37,90.5],[39,30]]},
      "gardenCorner": {"h":100,"via":[[19.5,14]]},
      "gardenStart": {"h":-90},
      "leftFlower": {"h":-90,"via":[[18.5,40.5]]},
      "parkRight": {"h":-90,"via":[[24,76.5]]}
    },
    "topFlowerShot": {
      "gardenCorner": {"h":90,"via":[[32,51.5],[28.5,111]]},
      "leftFlower": {"h":90,"via":[[52,52],[20,104]]},
      "parkRight": {"h":180,"via":[[42,95.5],[32.5,120]]},
      "tiltCheck": {"h":90,"via":[[45,36],[23.5,113.5]]}
    }
  },
  "park": {
    "parkLeft": {
      "flowerLane": {"h":90,"via":[[24,116]]},
      "tiltCheck": {"h":90,"via":[[30,60],[30,112]]},
      "topFlowerShot": {"h":180}
    },
    "parkRight": {
      "flowerLane": {"h":90,"via":[[27.5,95]]},
      "tiltCheck": {"h":90,"via":[[30,60],[24,92]]},
      "topFlowerShot": {"h":180,"via":[[49,118.5],[32.5,99.5]]}
    }
  }
};
