// Block times measured on the robot (auto event logs), written by `python tools/shotlog.py --times --write`.
// null = not enough data: Stinger, The Hive (field.js) and check.py use their built-in times.  Commit it.
(function (root) {
const M = {
 "updated": null,
 "logs": 0,
 "spinupS": null,
 "shootS": null,
 "collectFullS": null,
 "collectFullRate": null,
 "n": {}
};
if (typeof module !== 'undefined' && module.exports) module.exports = M; else root.MEASURED_TIMES = M;
})(typeof window !== 'undefined' ? window : this);
