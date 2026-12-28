// Standard routes for the playbook moves (tools/planner/moves.js): routes[to][from] and park[at][from] =
// {h: heading deg, via: [[x, y]...], mx: speed cap in/s}.  Written by Stinger (Save as standard route); commit it.
window.PLAN_ROUTES = {
  "routes": {
    "betterShot": {
      "gardenStart": {"h":180,"via":[[28.5,14]]}
    },
    "cornerPL": {
      "cornerPLApproach": {"h":90}
    },
    "cornerPLApproach": {
      "topFlower": {"h":90,"via":[[29.5,108]]},
      "topFlowerShot": {"h":100,"via":[[37.5,116.5],[30,111]]}
    },
    "flowerLane": {
      "allianceWall": {"h":90,"via":[[29.5,89.5]]},
      "corner": {"h":-180},
      "leftFlower": {"h":90},
      "leftStage": {"h":-180,"via":[[28,86.5]]},
      "tiltCheck": {"h":90}
    },
    "gardenClose": {
      "gardenStart": {"h":270,"via":[[23.5,14],[19,13.5]]},
      "leftFlower": {"h":90}
    },
    "gardenCorner": {
      "gardenClose": {"h":-90,"mx":40},
      "gardenStart": {"h":-90,"via":[[12.5,17]],"mx":40},
      "tiltCheck": {"h":-90,"via":[[8.5,15]],"mx":40},
      "topFlower": {"h":-90,"via":[[27,109.5],[30.5,40.5]]},
      "topFlowerShot": {"h":-90,"via":[[27.5,110.5],[28.5,35.5]]}
    },
    "gardenLane": {
      "cornerPL": {"h":90,"via":[[33.5,90.5]]},
      "preload": {"h":90}
    },
    "gardenShot": {
      "gardenStart2": {"h":-90},
      "leftFlower": {"h":90,"via":[[32.5,51]]},
      "tiltCheck": {"h":90}
    },
    "gardenShot2": {
      "loadingShot1": {"h":90,"via":[[25,123],[37,46.5]]}
    },
    "gardenShot3": {
      "cornerPL": {"h":90},
      "leftFlower": {"h":90}
    },
    "leftFlower": {
      "cornerPL": {"h":180,"via":[[24.5,123],[31,44.5]]},
      "gardenShot3": {"h":180,"via":[[24,39.5],[24,48.5]]},
      "loadingPL": {"h":180,"via":[[30.5,127.5],[38,45.5]]},
      "tiltCheck": {"h":180,"via":[[24.5,49]]},
      "topFlower": {"h":180,"via":[[30,100],[38,48]]},
      "topFlowerShot": {"h":180,"via":[[28,92],[28.7,48]]}
    },
    "leftStage": {
      "betterShot": {"h":180,"mx":40},
      "gardenLane": {"h":180,"via":[[32,48]],"mx":40},
      "leftFlower": {"h":-180},
      "tiltCheck": {"h":180,"mx":40},
      "topFlowerShot": {"h":180,"via":[[28.5,108]],"mx":40}
    },
    "loadingPLApproach": {
      "topFlower": {"h":180,"via":[[42,124.5],[20,133]]}
    },
    "loadingShot1": {
      "loadingStart": {"h":90}
    },
    "parkRight": {
      "allianceWall": {"h":-180}
    },
    "preload": {
      "preloadApproach": {"h":90}
    },
    "preloadApproach": {
      "topFlower": {"h":-170},
      "topFlowerShot": {"h":-170,"via":[[31,111],[38,79.5]]}
    },
    "tiltCheck": {
      "cornerPL": {"h":90,"via":[[32.5,116.5]]},
      "flowerLane": {"h":-90,"via":[[37,90.5],[39,30]]},
      "gardenCorner": {"h":100,"via":[[19.5,14]]},
      "gardenLane": {"h":90,"via":[[29.5,43]]},
      "gardenStart": {"h":-90},
      "leftFlower": {"h":-90,"via":[[24.5,49]]},
      "leftStage": {"h":90},
      "loadingPL": {"h":90,"via":[[33,132]]},
      "loadingShot1": {"h":90,"via":[[22.5,114],[29,61.5]]},
      "parkRight": {"h":-90,"via":[[24,76.5]]},
      "preload": {"h":90,"via":[[24,59]]},
      "tiltCheck": {"h":90}
    },
    "topFlower": {
      "gardenStart": {"h":90,"via":[[26,116.5],[48,115.8]]},
      "leftFlower": {"h":90,"via":[[28,84],[48,110]]},
      "tiltCheck": {"h":90,"via":[[28,100],[48,106]]}
    },
    "topFlowerShot": {
      "cornerPL": {"h":90},
      "gardenCorner": {"h":90,"via":[[32,51.5],[28.5,111]]},
      "gardenStart": {"h":90,"via":[[27.5,121.5]]},
      "leftFlower": {"h":90,"via":[[39,47],[20,104]]},
      "leftStage": {"h":90,"via":[[38,111.5]]},
      "loadingPL": {"h":90,"via":[[20.5,127]]},
      "loadingStart": {"h":90,"via":[[56.5,121]]},
      "parkRight": {"h":180,"via":[[42,95.5],[32.5,120]]},
      "preload": {"h":90},
      "tiltCheck": {"h":90,"via":[[31,37],[23.5,113.5]]}
    },
    "xy:30,36": {
      "leftFlower": {"h":90}
    },
    "xy:36,42": {
      "cornerPL": {"h":90}
    }
  },
  "park": {
    "parkLeft": {
      "allianceWall": {"h":180,"via":[[17.5,98.5]]},
      "corner": {"h":90,"via":[[13,133.5]]},
      "cornerPL": {"h":90},
      "flowerLane": {"h":90,"via":[[24,116]]},
      "gardenClose": {"h":-90,"via":[[30.5,42],[35,123]]},
      "gardenShot": {"h":-90,"via":[[73,114],[63,131]]},
      "gardenShot2": {"h":-180,"via":[[30,46.5],[48,125.5]]},
      "gardenShot3": {"h":90,"via":[[27,69],[33,120]]},
      "gardenStart2": {"h":-70,"via":[[63,55.5],[79.5,135.5]]},
      "loadingPL": {"h":180,"via":[[11,133.5]]},
      "tiltCheck": {"h":100,"via":[[24,63],[35.5,119.5]]},
      "topFlower": {"h":180},
      "topFlowerShot": {"h":180}
    },
    "parkRight": {
      "allianceWall": {"h":-180,"via":[[15,88.5]]},
      "cornerPL": {"h":90,"via":[[26.5,92]]},
      "flowerLane": {"h":90,"via":[[27.5,95]]},
      "gardenClose": {"h":90,"via":[[22,44.5]]},
      "gardenShot": {"h":-90,"via":[[66,80],[73.5,141]]},
      "gardenShot3": {"h":90},
      "leftStage": {"h":90,"via":[[9,53],[19.5,94]]},
      "loadingPL": {"h":180,"via":[[39,129],[25.5,94]]},
      "preload": {"h":90,"via":[[20,81.5]]},
      "tiltCheck": {"h":90,"via":[[23.5,38],[20,89]]},
      "topFlower": {"h":180,"via":[[46,121.5],[32.5,99.5]]},
      "topFlowerShot": {"h":180,"via":[[49,118.5],[32.5,99.5]]},
      "xy:30,36": {"h":90},
      "xy:36,42": {"h":90}
    }
  }
};
