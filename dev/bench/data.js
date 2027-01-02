window.BENCHMARK_DATA = {
  "lastUpdate": 1798848055082,
  "repoUrl": "https://github.com/open-planning/roboplan",
  "entries": {
    "Benchmark": [
      {
        "commit": {
          "author": {
            "name": "open-planning",
            "username": "open-planning"
          },
          "committer": {
            "name": "open-planning",
            "username": "open-planning"
          },
          "id": "1390424e223adaaff416a1f42e1f9f385cf4a3e3",
          "message": "Add benchmarks and actually check CI",
          "timestamp": "2026-09-28T16:35:31Z",
          "url": "https://github.com/open-planning/roboplan/pull/357/commits/1390424e223adaaff416a1f42e1f9f385cf4a3e3"
        },
        "date": 1790651915758,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 1.7148909204581977,
            "unit": "iter/sec",
            "range": "stddev: 0.4693640809422838",
            "extra": "mean: 583.1274678 msec\nrounds: 5"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.873719811895632,
            "unit": "iter/sec",
            "range": "stddev: 0.0683900730211882",
            "extra": "mean: 127.00477333333579 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 3.2206435646622773,
            "unit": "iter/sec",
            "range": "stddev: 0.12191830071476292",
            "extra": "mean: 310.4969488000023 msec\nrounds: 5"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 7.625481160521627,
            "unit": "iter/sec",
            "range": "stddev: 0.09173363741332",
            "extra": "mean: 131.13926570000132 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 1.8628787440932197,
            "unit": "iter/sec",
            "range": "stddev: 0.5079338647316666",
            "extra": "mean: 536.8035913076903 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.0194991327486598,
            "unit": "iter/sec",
            "range": "stddev: 0.5823827913252341",
            "extra": "mean: 331.18075417021123 msec\nrounds: 47"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 9.865084864154156,
            "unit": "iter/sec",
            "range": "stddev: 0.06069557887876339",
            "extra": "mean: 101.36760238460869 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 27.890995238842123,
            "unit": "iter/sec",
            "range": "stddev: 0.010079447275121821",
            "extra": "mean: 35.8538657884592 msec\nrounds: 52"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.3922701186660971,
            "unit": "iter/sec",
            "range": "stddev: 1.3641472353644701",
            "extra": "mean: 2.5492637659999957 sec\nrounds: 5"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 12.471018133296969,
            "unit": "iter/sec",
            "range": "stddev: 0.024687512540151495",
            "extra": "mean: 80.18591499999924 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 67.52681144654014,
            "unit": "iter/sec",
            "range": "stddev: 0.011356191578242874",
            "extra": "mean: 14.80893260881544 msec\nrounds: 363"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 88.09445513359162,
            "unit": "iter/sec",
            "range": "stddev: 0.009301362464880709",
            "extra": "mean: 11.35145223934402 msec\nrounds: 305"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 433.32509345864776,
            "unit": "iter/sec",
            "range": "stddev: 0.00011876416207058834",
            "extra": "mean: 2.3077361895161745 msec\nrounds: 496"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 397.42112312725294,
            "unit": "iter/sec",
            "range": "stddev: 0.0002153374871188758",
            "extra": "mean: 2.516222570484265 msec\nrounds: 454"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "name": "open-planning",
            "username": "open-planning"
          },
          "committer": {
            "name": "open-planning",
            "username": "open-planning"
          },
          "id": "964ebe9c3df7fc03b6fb4b4049bf91ae363957b3",
          "message": "Add benchmarks and actually check CI",
          "timestamp": "2026-10-07T11:27:07Z",
          "url": "https://github.com/open-planning/roboplan/pull/357/commits/964ebe9c3df7fc03b6fb4b4049bf91ae363957b3"
        },
        "date": 1791388072294,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 464.1912300058815,
            "unit": "iter/sec",
            "range": "stddev: 0.00017644765444384982",
            "extra": "mean: 2.154284560669812 msec\nrounds: 478"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 841.4304322432565,
            "unit": "iter/sec",
            "range": "stddev: 0.000045798216781182216",
            "extra": "mean: 1.1884523802330234 msec\nrounds: 860"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4828.633180302709,
            "unit": "iter/sec",
            "range": "stddev: 0.000004282475630168403",
            "extra": "mean: 207.0979431776405 usec\nrounds: 4910"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 83.88714401654474,
            "unit": "iter/sec",
            "range": "stddev: 0.008875614509006823",
            "extra": "mean: 11.920777751150688 msec\nrounds: 434"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 474.48701353440856,
            "unit": "iter/sec",
            "range": "stddev: 0.00009141336008867649",
            "extra": "mean: 2.107539240223026 msec\nrounds: 537"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 290.00562434932004,
            "unit": "iter/sec",
            "range": "stddev: 0.00003590216415455501",
            "extra": "mean: 3.4482089864418337 msec\nrounds: 295"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 511.56753610457633,
            "unit": "iter/sec",
            "range": "stddev: 0.000028085529654542372",
            "extra": "mean: 1.9547761134623225 msec\nrounds: 520"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1959.8303904597003,
            "unit": "iter/sec",
            "range": "stddev: 0.000008733581801888688",
            "extra": "mean: 510.2482362085623 usec\nrounds: 1994"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 514.3738974426136,
            "unit": "iter/sec",
            "range": "stddev: 0.0001016247100907402",
            "extra": "mean: 1.944111093062543 msec\nrounds: 591"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 114.26313788772649,
            "unit": "iter/sec",
            "range": "stddev: 0.006935909888080832",
            "extra": "mean: 8.751728846993396 msec\nrounds: 366"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 218.2460602984489,
            "unit": "iter/sec",
            "range": "stddev: 0.00006341876621784274",
            "extra": "mean: 4.581984200001191 msec\nrounds: 225"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 385.07665939039043,
            "unit": "iter/sec",
            "range": "stddev: 0.000020539677335133854",
            "extra": "mean: 2.596885517764401 msec\nrounds: 394"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2707.1986965024853,
            "unit": "iter/sec",
            "range": "stddev: 0.00003134781374612189",
            "extra": "mean: 369.38552064609496 usec\nrounds: 2785"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 23.442420985395344,
            "unit": "iter/sec",
            "range": "stddev: 0.00024023901944389707",
            "extra": "mean: 42.65771016666756 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 39.49022268979967,
            "unit": "iter/sec",
            "range": "stddev: 0.00014413843506014945",
            "extra": "mean: 25.322723750005594 msec\nrounds: 40"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2289.8320128686732,
            "unit": "iter/sec",
            "range": "stddev: 0.000008954930368778484",
            "extra": "mean: 436.71325860590633 usec\nrounds: 2324"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1515.1991360389827,
            "unit": "iter/sec",
            "range": "stddev: 0.000012292801635800341",
            "extra": "mean: 659.9792569933675 usec\nrounds: 1537"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.3039489928280203,
            "unit": "iter/sec",
            "range": "stddev: 0.35237579700662014",
            "extra": "mean: 434.03738672727013 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 10.430349565012298,
            "unit": "iter/sec",
            "range": "stddev: 0.053677360507299085",
            "extra": "mean: 95.87406383333624 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.836513186869488,
            "unit": "iter/sec",
            "range": "stddev: 0.23728947929123542",
            "extra": "mean: 352.5455142000055 msec\nrounds: 5"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 4.295452119236961,
            "unit": "iter/sec",
            "range": "stddev: 0.3117178761455457",
            "extra": "mean: 232.80436429998872 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.36761361571544837,
            "unit": "iter/sec",
            "range": "stddev: 5.333203426129904",
            "extra": "mean: 2.7202474479999967 sec\nrounds: 46"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.518265847854868,
            "unit": "iter/sec",
            "range": "stddev: 0.44809321906875255",
            "extra": "mean: 221.32385160000467 msec\nrounds: 5"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 10.146636191097473,
            "unit": "iter/sec",
            "range": "stddev: 0.061861361709532624",
            "extra": "mean: 98.55482951851442 msec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 37.861227071329,
            "unit": "iter/sec",
            "range": "stddev: 0.007015908120956612",
            "extra": "mean: 26.41224485714742 msec\nrounds: 56"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.15726026456059672,
            "unit": "iter/sec",
            "range": "stddev: 5.548792707852376",
            "extra": "mean: 6.358885398000029 sec\nrounds: 5"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 16.076060780135258,
            "unit": "iter/sec",
            "range": "stddev: 0.014717242614637317",
            "extra": "mean: 62.20429330770335 msec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.06341194213598926,
            "unit": "iter/sec",
            "range": "stddev: 9.73929209842277",
            "extra": "mean: 15.769900216200018 sec\nrounds: 5"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.537008334438548,
            "unit": "iter/sec",
            "range": "stddev: 0.04934423183553806",
            "extra": "mean: 180.6029428889057 msec\nrounds: 9"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "7966037+eholum@users.noreply.github.com",
            "name": "Erik Holum",
            "username": "eholum"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "3ca0fdb2a121b166d8a2cb90d0e4611e33a41edf",
          "message": "Add benchmarks and actually check CI (#357)",
          "timestamp": "2026-10-11T14:40:42-04:00",
          "tree_id": "302dffaec4b81934957d67abff098464700cb44d",
          "url": "https://github.com/open-planning/roboplan/commit/3ca0fdb2a121b166d8a2cb90d0e4611e33a41edf"
        },
        "date": 1791745044165,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 459.3591231832644,
            "unit": "iter/sec",
            "range": "stddev: 0.00019571201606313955",
            "extra": "mean: 2.1769459874230983 msec\nrounds: 477"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 840.487977434258,
            "unit": "iter/sec",
            "range": "stddev: 0.00005226451101255634",
            "extra": "mean: 1.1897850140018438 msec\nrounds: 857"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4724.128029991241,
            "unit": "iter/sec",
            "range": "stddev: 0.000017136415294578403",
            "extra": "mean: 211.6792757629505 usec\nrounds: 4881"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 84.22780593749323,
            "unit": "iter/sec",
            "range": "stddev: 0.008831277535523669",
            "extra": "mean: 11.872563803242311 msec\nrounds: 432"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 470.53067902178867,
            "unit": "iter/sec",
            "range": "stddev: 0.00008949173988982897",
            "extra": "mean: 2.1252599343340446 msec\nrounds: 533"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 291.3403622621772,
            "unit": "iter/sec",
            "range": "stddev: 0.00002509222415857987",
            "extra": "mean: 3.432411466215244 msec\nrounds: 296"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 510.8202808172579,
            "unit": "iter/sec",
            "range": "stddev: 0.00002471310294282884",
            "extra": "mean: 1.9576356647392832 msec\nrounds: 519"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1872.6968106747283,
            "unit": "iter/sec",
            "range": "stddev: 0.000016700069330480697",
            "extra": "mean: 533.9892684709076 usec\nrounds: 1922"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 503.67196449330373,
            "unit": "iter/sec",
            "range": "stddev: 0.00010671071183341193",
            "extra": "mean: 1.985419222223346 msec\nrounds: 585"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 106.26629190500128,
            "unit": "iter/sec",
            "range": "stddev: 0.007479978218434312",
            "extra": "mean: 9.410321768769052 msec\nrounds: 333"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 209.4641015289486,
            "unit": "iter/sec",
            "range": "stddev: 0.0001194565749527266",
            "extra": "mean: 4.774087744394697 msec\nrounds: 223"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 376.03737997047284,
            "unit": "iter/sec",
            "range": "stddev: 0.0000490940492803008",
            "extra": "mean: 2.6593100932639246 msec\nrounds: 386"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2694.5902754263957,
            "unit": "iter/sec",
            "range": "stddev: 0.000008528533283953547",
            "extra": "mean: 371.11393487893395 usec\nrounds: 2718"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 22.79423000082193,
            "unit": "iter/sec",
            "range": "stddev: 0.00025827316141688875",
            "extra": "mean: 43.870751500004225 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 38.347213467778204,
            "unit": "iter/sec",
            "range": "stddev: 0.00011314776288295771",
            "extra": "mean: 26.077514102563526 msec\nrounds: 39"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2252.6831263697895,
            "unit": "iter/sec",
            "range": "stddev: 0.000009707257139061466",
            "extra": "mean: 443.9150754467208 usec\nrounds: 2293"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1481.3217309716833,
            "unit": "iter/sec",
            "range": "stddev: 0.000011005806435306946",
            "extra": "mean: 675.0727941755388 usec\nrounds: 1511"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.861838021663376,
            "unit": "iter/sec",
            "range": "stddev: 0.23204359446219716",
            "extra": "mean: 349.4257859565278 msec\nrounds: 23"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 9.56588979641406,
            "unit": "iter/sec",
            "range": "stddev: 0.06127705557678178",
            "extra": "mean: 104.53810584090851 msec\nrounds: 88"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.436744300074576,
            "unit": "iter/sec",
            "range": "stddev: 0.20782981914308532",
            "extra": "mean: 410.38364180000144 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 5.869973611394079,
            "unit": "iter/sec",
            "range": "stddev: 0.13318994516346128",
            "extra": "mean: 170.35851712500403 msec\nrounds: 40"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.3346464200765645,
            "unit": "iter/sec",
            "range": "stddev: 4.62667962363113",
            "extra": "mean: 2.9882285899583443 sec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.8858946179723626,
            "unit": "iter/sec",
            "range": "stddev: 0.4258042626573952",
            "extra": "mean: 257.34099822856086 msec\nrounds: 35"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 10.863422825580104,
            "unit": "iter/sec",
            "range": "stddev: 0.04190095662204475",
            "extra": "mean: 92.0520186000033 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 33.87040533427335,
            "unit": "iter/sec",
            "range": "stddev: 0.008270664887962388",
            "extra": "mean: 29.524299757585226 msec\nrounds: 66"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.10908747947179147,
            "unit": "iter/sec",
            "range": "stddev: 7.759914634940738",
            "extra": "mean: 9.166954858999986 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 14.407495735936392,
            "unit": "iter/sec",
            "range": "stddev: 0.030780333401416556",
            "extra": "mean: 69.40831483334857 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.13982359861314686,
            "unit": "iter/sec",
            "range": "stddev: 8.762913609775273",
            "extra": "mean: 7.1518685681000305 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.526365051430091,
            "unit": "iter/sec",
            "range": "stddev: 0.08620364820565403",
            "extra": "mean: 220.92782809995697 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "d3201c12dcbb75510b8e8c9f6a17f95f9eccd40f",
          "message": "Switch to nanoflann for RRT K-D trees (#376)",
          "timestamp": "2026-10-14T10:05:32-04:00",
          "tree_id": "b8f23bae0237e3be8582a6ad4d01d9de39b1f1aa",
          "url": "https://github.com/open-planning/roboplan/commit/d3201c12dcbb75510b8e8c9f6a17f95f9eccd40f"
        },
        "date": 1791987744085,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 363.98298443829407,
            "unit": "iter/sec",
            "range": "stddev: 0.00019890929535510196",
            "extra": "mean: 2.7473811764668623 msec\nrounds: 374"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 654.1860538595031,
            "unit": "iter/sec",
            "range": "stddev: 0.000028165815064855895",
            "extra": "mean: 1.5286171175620413 msec\nrounds: 672"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3740.1995106094882,
            "unit": "iter/sec",
            "range": "stddev: 0.000009707825123441527",
            "extra": "mean: 267.36541651411636 usec\nrounds: 3815"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 65.59562945136068,
            "unit": "iter/sec",
            "range": "stddev: 0.011250156328430674",
            "extra": "mean: 15.244918119758303 msec\nrounds: 334"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 368.46753888946404,
            "unit": "iter/sec",
            "range": "stddev: 0.00012212721467003317",
            "extra": "mean: 2.713943277103681 msec\nrounds: 415"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 224.40289970026095,
            "unit": "iter/sec",
            "range": "stddev: 0.000047788009177112626",
            "extra": "mean: 4.456270401744889 msec\nrounds: 229"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 397.9921481331272,
            "unit": "iter/sec",
            "range": "stddev: 0.000024782594139540088",
            "extra": "mean: 2.512612383663164 msec\nrounds: 404"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1505.4932810354182,
            "unit": "iter/sec",
            "range": "stddev: 0.000020788183409843985",
            "extra": "mean: 664.2341168817704 usec\nrounds: 1540"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 397.98380846479284,
            "unit": "iter/sec",
            "range": "stddev: 0.00012763996936912143",
            "extra": "mean: 2.5126650349356203 msec\nrounds: 458"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 88.05377531225221,
            "unit": "iter/sec",
            "range": "stddev: 0.008833195957525092",
            "extra": "mean: 11.356696478417268 msec\nrounds: 278"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 164.29936749367485,
            "unit": "iter/sec",
            "range": "stddev: 0.00008395242274966219",
            "extra": "mean: 6.086450698226199 msec\nrounds: 169"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 295.55306100509785,
            "unit": "iter/sec",
            "range": "stddev: 0.00005956379822963712",
            "extra": "mean: 3.3834872039533757 msec\nrounds: 304"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2140.9508013677982,
            "unit": "iter/sec",
            "range": "stddev: 0.000011685280511823536",
            "extra": "mean: 467.0821951448515 usec\nrounds: 2183"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 17.744639448915112,
            "unit": "iter/sec",
            "range": "stddev: 0.00024917064579866265",
            "extra": "mean: 56.35504755556693 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 29.755806858355815,
            "unit": "iter/sec",
            "range": "stddev: 0.00014963638439050405",
            "extra": "mean: 33.60688569999866 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1774.15668091115,
            "unit": "iter/sec",
            "range": "stddev: 0.000023049236406360754",
            "extra": "mean: 563.6480761588836 usec\nrounds: 1812"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1178.5010403847093,
            "unit": "iter/sec",
            "range": "stddev: 0.000015361753072798298",
            "extra": "mean: 848.5355258350561 usec\nrounds: 1200"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 1.8895203215887864,
            "unit": "iter/sec",
            "range": "stddev: 0.2920372577961875",
            "extra": "mean: 529.2348478999997 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.047368137273195,
            "unit": "iter/sec",
            "range": "stddev: 0.08164527454376812",
            "extra": "mean: 141.89694372726854 msec\nrounds: 44"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.2679961581532637,
            "unit": "iter/sec",
            "range": "stddev: 0.7640369678913431",
            "extra": "mean: 788.6459225999715 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 4.56800752694066,
            "unit": "iter/sec",
            "range": "stddev: 0.11748374360863699",
            "extra": "mean: 218.91382492308017 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.24254822968652184,
            "unit": "iter/sec",
            "range": "stddev: 5.1621859692168774",
            "extra": "mean: 4.122891357700018 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.30930634667187,
            "unit": "iter/sec",
            "range": "stddev: 0.39863080671360246",
            "extra": "mean: 232.0559086666726 msec\nrounds: 36"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 8.729110170045793,
            "unit": "iter/sec",
            "range": "stddev: 0.07216038653156998",
            "extra": "mean: 114.55921400001691 msec\nrounds: 22"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 26.950832956750585,
            "unit": "iter/sec",
            "range": "stddev: 0.01215696665498648",
            "extra": "mean: 37.10460458141507 msec\nrounds: 43"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.1385667043307481,
            "unit": "iter/sec",
            "range": "stddev: 8.279310130899741",
            "extra": "mean: 7.2167408817999785 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 12.012634967856727,
            "unit": "iter/sec",
            "range": "stddev: 0.02095928748751749",
            "extra": "mean: 83.24568278947864 msec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.3732164752401204,
            "unit": "iter/sec",
            "range": "stddev: 4.227604899123313",
            "extra": "mean: 2.6794101181000087 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.8706754804654144,
            "unit": "iter/sec",
            "range": "stddev: 0.055410261903263015",
            "extra": "mean: 258.35283919998346 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "3546dd1f0f6e51dcd4d46ff452a7fdb6ae3873f2",
          "message": "Change OInK to solve cascade of QPs + add Relative pose constraint (#363)",
          "timestamp": "2026-10-14T14:24:06-04:00",
          "tree_id": "8069a6e30bc375f0001cc43fce1a0db22cb5dbc3",
          "url": "https://github.com/open-planning/roboplan/commit/3546dd1f0f6e51dcd4d46ff452a7fdb6ae3873f2"
        },
        "date": 1792002972511,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 470.94791242639116,
            "unit": "iter/sec",
            "range": "stddev: 0.000018175282207558704",
            "extra": "mean: 2.1233770733749653 msec\nrounds: 477"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 831.633341082093,
            "unit": "iter/sec",
            "range": "stddev: 0.00001959049300048829",
            "extra": "mean: 1.202452992924543 msec\nrounds: 848"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4849.266187590551,
            "unit": "iter/sec",
            "range": "stddev: 0.000006105360355072401",
            "extra": "mean: 206.2167679223377 usec\nrounds: 4938"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 83.95690970167847,
            "unit": "iter/sec",
            "range": "stddev: 0.008816826494744183",
            "extra": "mean: 11.910871940776161 msec\nrounds: 439"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 475.07493642379376,
            "unit": "iter/sec",
            "range": "stddev: 0.00009125868269569677",
            "extra": "mean: 2.1049310820892124 msec\nrounds: 536"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 271.81602347562773,
            "unit": "iter/sec",
            "range": "stddev: 0.000030045919407659077",
            "extra": "mean: 3.678958978257824 msec\nrounds: 276"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 456.14859653525303,
            "unit": "iter/sec",
            "range": "stddev: 0.000029983791142811406",
            "extra": "mean: 2.192268062634971 msec\nrounds: 463"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1933.4413521323027,
            "unit": "iter/sec",
            "range": "stddev: 0.00005137197369284953",
            "extra": "mean: 517.2124817218513 usec\nrounds: 1997"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 512.1246521715716,
            "unit": "iter/sec",
            "range": "stddev: 0.00010277515498052596",
            "extra": "mean: 1.9526496054421159 msec\nrounds: 588"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 112.61554497995019,
            "unit": "iter/sec",
            "range": "stddev: 0.007044303150145722",
            "extra": "mean: 8.879768775953957 msec\nrounds: 366"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 183.08811373254426,
            "unit": "iter/sec",
            "range": "stddev: 0.0001333180240276966",
            "extra": "mean: 5.461851015958379 msec\nrounds: 188"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 319.9817168513809,
            "unit": "iter/sec",
            "range": "stddev: 0.00003845791122295374",
            "extra": "mean: 3.1251785565750345 msec\nrounds: 327"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2780.5765835654015,
            "unit": "iter/sec",
            "range": "stddev: 0.000006504542521345972",
            "extra": "mean: 359.63763987314724 usec\nrounds: 2824"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 28.73164838224113,
            "unit": "iter/sec",
            "range": "stddev: 0.0020574136507165042",
            "extra": "mean: 34.80482521212025 msec\nrounds: 33"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 51.3004245879717,
            "unit": "iter/sec",
            "range": "stddev: 0.0017391299825335977",
            "extra": "mean: 19.493016052628693 msec\nrounds: 57"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2295.7025810499554,
            "unit": "iter/sec",
            "range": "stddev: 0.00000855709766475309",
            "extra": "mean: 435.59649592877275 usec\nrounds: 2333"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1516.58530147374,
            "unit": "iter/sec",
            "range": "stddev: 0.000010994255566610021",
            "extra": "mean: 659.37603313724 usec\nrounds: 1539"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.979894355390729,
            "unit": "iter/sec",
            "range": "stddev: 0.23867114347541565",
            "extra": "mean: 335.5823665999992 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 8.648378314049776,
            "unit": "iter/sec",
            "range": "stddev: 0.04989998981349673",
            "extra": "mean: 115.62861425424046 msec\nrounds: 59"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.264060230448308,
            "unit": "iter/sec",
            "range": "stddev: 0.43276022937142483",
            "extra": "mean: 441.6843627000105 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.845591462937389,
            "unit": "iter/sec",
            "range": "stddev: 0.11602172251474356",
            "extra": "mean: 146.07941555000536 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.4228644404370382,
            "unit": "iter/sec",
            "range": "stddev: 5.2844982601961314",
            "extra": "mean: 2.364824053227274 sec\nrounds: 22"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 2.2799754006583877,
            "unit": "iter/sec",
            "range": "stddev: 0.5772992870620315",
            "extra": "mean: 438.6012233777744 msec\nrounds: 90"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 10.038923810170541,
            "unit": "iter/sec",
            "range": "stddev: 0.04625097394404062",
            "extra": "mean: 99.61227108695549 msec\nrounds: 23"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 35.387243197628024,
            "unit": "iter/sec",
            "range": "stddev: 0.008007490151549725",
            "extra": "mean: 28.258770947916883 msec\nrounds: 96"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.23620707638810376,
            "unit": "iter/sec",
            "range": "stddev: 4.78700490685278",
            "extra": "mean: 4.2335734191000025 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 17.131653914422895,
            "unit": "iter/sec",
            "range": "stddev: 0.01706371271825094",
            "extra": "mean: 58.371480359996895 msec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.3429793193108887,
            "unit": "iter/sec",
            "range": "stddev: 4.364596518137476",
            "extra": "mean: 2.9156276885999772 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.187385018987343,
            "unit": "iter/sec",
            "range": "stddev: 0.1365407728441218",
            "extra": "mean: 238.8125274999993 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "b1f4442b20a5037e959db57007722356b8307145",
          "message": "Iterative interface for OInK (#371)",
          "timestamp": "2026-10-14T22:13:21-04:00",
          "tree_id": "041412f795697c7edfcc3f870668eeb38b6d8ac8",
          "url": "https://github.com/open-planning/roboplan/commit/b1f4442b20a5037e959db57007722356b8307145"
        },
        "date": 1792031198308,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 193.66622745010724,
            "unit": "iter/sec",
            "range": "stddev: 0.00006346951667716858",
            "extra": "mean: 5.163522897959183 msec\nrounds: 196"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 232.01110613377045,
            "unit": "iter/sec",
            "range": "stddev: 0.00009133596261295548",
            "extra": "mean: 4.310138495798692 msec\nrounds: 238"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4918.473333669467,
            "unit": "iter/sec",
            "range": "stddev: 0.000006836728389358372",
            "extra": "mean: 203.3151208027272 usec\nrounds: 5033"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 90.83352791333459,
            "unit": "iter/sec",
            "range": "stddev: 0.007986471726548358",
            "extra": "mean: 11.009150728507567 msec\nrounds: 442"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 497.9125583010057,
            "unit": "iter/sec",
            "range": "stddev: 0.00009146150925875458",
            "extra": "mean: 2.008384772242408 msec\nrounds: 562"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 111.97385418680234,
            "unit": "iter/sec",
            "range": "stddev: 0.00014996612757076062",
            "extra": "mean: 8.930656243481025 msec\nrounds: 115"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 133.33857942203826,
            "unit": "iter/sec",
            "range": "stddev: 0.0001363933809575142",
            "extra": "mean: 7.499704919120501 msec\nrounds: 136"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2009.4132448710761,
            "unit": "iter/sec",
            "range": "stddev: 0.000014346037956973464",
            "extra": "mean: 497.65771304257527 usec\nrounds: 2070"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 534.2045469474598,
            "unit": "iter/sec",
            "range": "stddev: 0.00009723879564299315",
            "extra": "mean: 1.8719421347387974 msec\nrounds: 616"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 122.92620249740789,
            "unit": "iter/sec",
            "range": "stddev: 0.006297470173724979",
            "extra": "mean: 8.13496211290743 msec\nrounds: 372"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 78.16368959397289,
            "unit": "iter/sec",
            "range": "stddev: 0.00021559180496272574",
            "extra": "mean: 12.793664234564341 msec\nrounds: 81"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 91.74510298751356,
            "unit": "iter/sec",
            "range": "stddev: 0.00018594823777221865",
            "extra": "mean: 10.899764319149538 msec\nrounds: 94"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2851.339751186717,
            "unit": "iter/sec",
            "range": "stddev: 0.000009980155976231413",
            "extra": "mean: 350.71232727836235 usec\nrounds: 2918"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 12.763047501222282,
            "unit": "iter/sec",
            "range": "stddev: 0.0006629465805182734",
            "extra": "mean: 78.35119315384767 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 16.166098268554165,
            "unit": "iter/sec",
            "range": "stddev: 0.0005432112344334086",
            "extra": "mean: 61.85784494117369 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2374.7268023947977,
            "unit": "iter/sec",
            "range": "stddev: 0.000011364762260066517",
            "extra": "mean: 421.1010710754383 usec\nrounds: 2434"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1527.9841607626672,
            "unit": "iter/sec",
            "range": "stddev: 0.00008018149470553291",
            "extra": "mean: 654.4570458772735 usec\nrounds: 1613"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 4.221729163846242,
            "unit": "iter/sec",
            "range": "stddev: 0.15938408104883026",
            "extra": "mean: 236.8697662000045 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 9.395594050453635,
            "unit": "iter/sec",
            "range": "stddev: 0.07927844006339174",
            "extra": "mean: 106.43286572728398 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.9266960290998307,
            "unit": "iter/sec",
            "range": "stddev: 0.18548569451765684",
            "extra": "mean: 341.6822211999829 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.727000112854119,
            "unit": "iter/sec",
            "range": "stddev: 0.07245530007014948",
            "extra": "mean: 148.65467269566045 msec\nrounds: 23"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.40388347714575995,
            "unit": "iter/sec",
            "range": "stddev: 4.244964227681218",
            "extra": "mean: 2.4759616488076928 sec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 6.3512022034094135,
            "unit": "iter/sec",
            "range": "stddev: 0.31604352948547154",
            "extra": "mean: 157.45050589999892 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 9.472398920658225,
            "unit": "iter/sec",
            "range": "stddev: 0.044161294842676634",
            "extra": "mean: 105.56987816667156 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 36.9642640686636,
            "unit": "iter/sec",
            "range": "stddev: 0.005946374448525706",
            "extra": "mean: 27.053155938460804 msec\nrounds: 65"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.46230130252801427,
            "unit": "iter/sec",
            "range": "stddev: 4.1873806699899765",
            "extra": "mean: 2.163091461200031 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 17.52911919751357,
            "unit": "iter/sec",
            "range": "stddev: 0.013292740673873926",
            "extra": "mean: 57.04793200002003 msec\nrounds: 22"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.18016675779567953,
            "unit": "iter/sec",
            "range": "stddev: 5.3883476691538785",
            "extra": "mean: 5.550413473799995 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.381209720882038,
            "unit": "iter/sec",
            "range": "stddev: 0.08304683108243566",
            "extra": "mean: 185.8318206999911 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "andrew.hoelscher@pal-robotics.com",
            "name": "Andrew Hoelscher",
            "username": "andrewhoelscher"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "e8cc55fadb4514b66c2b49255f09d786471202be",
          "message": "Bind refreshContext; remove scene argument (#379)",
          "timestamp": "2026-10-15T20:33:09-04:00",
          "tree_id": "e49e53c717175ff23510077a240a8dfce7b3e821",
          "url": "https://github.com/open-planning/roboplan/commit/e8cc55fadb4514b66c2b49255f09d786471202be"
        },
        "date": 1792111703961,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 184.12568844851347,
            "unit": "iter/sec",
            "range": "stddev: 0.00004614056403206554",
            "extra": "mean: 5.431072700535358 msec\nrounds: 187"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 222.46026965127416,
            "unit": "iter/sec",
            "range": "stddev: 0.000030025389150791166",
            "extra": "mean: 4.495184697778112 msec\nrounds: 225"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4899.769973329534,
            "unit": "iter/sec",
            "range": "stddev: 0.000004928696768266133",
            "extra": "mean: 204.09121355557664 usec\nrounds: 4987"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 82.89827829055871,
            "unit": "iter/sec",
            "range": "stddev: 0.008878629733397756",
            "extra": "mean: 12.062976706162667 msec\nrounds: 422"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 474.8488275150318,
            "unit": "iter/sec",
            "range": "stddev: 0.00009577776632976446",
            "extra": "mean: 2.1059333877545354 msec\nrounds: 539"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 107.68444733007266,
            "unit": "iter/sec",
            "range": "stddev: 0.00010660781991534476",
            "extra": "mean: 9.286392090909988 msec\nrounds: 110"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 128.36948063861865,
            "unit": "iter/sec",
            "range": "stddev: 0.00028226151181216086",
            "extra": "mean: 7.790013600001744 msec\nrounds: 130"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1978.1205050922645,
            "unit": "iter/sec",
            "range": "stddev: 0.000010934894471548567",
            "extra": "mean: 505.53037462869713 usec\nrounds: 2018"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 512.7701706698529,
            "unit": "iter/sec",
            "range": "stddev: 0.0001011241329341764",
            "extra": "mean: 1.9501914448214857 msec\nrounds: 589"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 111.41814539738913,
            "unit": "iter/sec",
            "range": "stddev: 0.007010453115844669",
            "extra": "mean: 8.975198756300902 msec\nrounds: 357"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 76.22814930343175,
            "unit": "iter/sec",
            "range": "stddev: 0.00021811275616793926",
            "extra": "mean: 13.118513425000344 msec\nrounds: 80"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 89.35454671123179,
            "unit": "iter/sec",
            "range": "stddev: 0.00008604976318285604",
            "extra": "mean: 11.191372311827763 msec\nrounds: 93"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2662.7261482918343,
            "unit": "iter/sec",
            "range": "stddev: 0.000035580163907171664",
            "extra": "mean: 375.5549554510178 usec\nrounds: 2761"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 12.190859793339818,
            "unit": "iter/sec",
            "range": "stddev: 0.0008654441575675209",
            "extra": "mean: 82.02866876923036 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 15.600963151202054,
            "unit": "iter/sec",
            "range": "stddev: 0.00045020367056798085",
            "extra": "mean: 64.09860662499867 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2275.565476571794,
            "unit": "iter/sec",
            "range": "stddev: 0.000007561146969537279",
            "extra": "mean: 439.4512090711313 usec\nrounds: 2315"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1474.7648757956458,
            "unit": "iter/sec",
            "range": "stddev: 0.000011538681983389936",
            "extra": "mean: 678.0741909522987 usec\nrounds: 1503"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.0934455646933237,
            "unit": "iter/sec",
            "range": "stddev: 0.3200436362001047",
            "extra": "mean: 323.26413349999825 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 8.463740350907194,
            "unit": "iter/sec",
            "range": "stddev: 0.0656480479953184",
            "extra": "mean: 118.15107252112405 msec\nrounds: 71"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.9898791037600967,
            "unit": "iter/sec",
            "range": "stddev: 0.12917028395947563",
            "extra": "mean: 334.4616839999958 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.454908008367682,
            "unit": "iter/sec",
            "range": "stddev: 0.10091143176095475",
            "extra": "mean: 154.9208755111105 msec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.2605940478944434,
            "unit": "iter/sec",
            "range": "stddev: 7.116490054638767",
            "extra": "mean: 3.837386187750004 sec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.066917481266256,
            "unit": "iter/sec",
            "range": "stddev: 0.4161621346016221",
            "extra": "mean: 245.8864741186351 msec\nrounds: 59"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 9.253818683276076,
            "unit": "iter/sec",
            "range": "stddev: 0.0542979190365643",
            "extra": "mean: 108.06349618749778 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 36.32159883921393,
            "unit": "iter/sec",
            "range": "stddev: 0.007792251427378636",
            "extra": "mean: 27.531827671648884 msec\nrounds: 67"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.19021364220534795,
            "unit": "iter/sec",
            "range": "stddev: 6.024263963052588",
            "extra": "mean: 5.257246475100009 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 16.659438991278368,
            "unit": "iter/sec",
            "range": "stddev: 0.013973059863965598",
            "extra": "mean: 60.02603091998026 msec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.2007768876148417,
            "unit": "iter/sec",
            "range": "stddev: 5.002261302796409",
            "extra": "mean: 4.980652961999988 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.323032299426911,
            "unit": "iter/sec",
            "range": "stddev: 0.07934799865174234",
            "extra": "mean: 231.31911370002172 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "andrew.hoelscher@pal-robotics.com",
            "name": "Andrew Hoelscher",
            "username": "andrewhoelscher"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "8a84cd2636fa3d5f1ffc7001e933163111fc32e2",
          "message": "Add joint limits + pullback to PositionLimit (#378)",
          "timestamp": "2026-10-16T07:50:34-04:00",
          "tree_id": "5abd1290a69a9ed33bae72dcaad86fefe9e46da5",
          "url": "https://github.com/open-planning/roboplan/commit/8a84cd2636fa3d5f1ffc7001e933163111fc32e2"
        },
        "date": 1792152540359,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 139.84141298348501,
            "unit": "iter/sec",
            "range": "stddev: 0.00004586150869870748",
            "extra": "mean: 7.1509574929573825 msec\nrounds: 142"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 169.24341615254204,
            "unit": "iter/sec",
            "range": "stddev: 0.00018052907762199959",
            "extra": "mean: 5.908649345027889 msec\nrounds: 171"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3782.1345629041734,
            "unit": "iter/sec",
            "range": "stddev: 0.000009644747192139",
            "extra": "mean: 264.40095754608313 usec\nrounds: 3863"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 65.53735379735303,
            "unit": "iter/sec",
            "range": "stddev: 0.011291668063656436",
            "extra": "mean: 15.258473863502077 msec\nrounds: 337"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 369.7678290082108,
            "unit": "iter/sec",
            "range": "stddev: 0.00011926972606062263",
            "extra": "mean: 2.7043996842077753 msec\nrounds: 418"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 83.57735150450752,
            "unit": "iter/sec",
            "range": "stddev: 0.00011166561903056784",
            "extra": "mean: 11.964963976467569 msec\nrounds: 85"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 99.11323691137187,
            "unit": "iter/sec",
            "range": "stddev: 0.00005568229827271515",
            "extra": "mean: 10.089469693076524 msec\nrounds: 101"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1531.9365433164262,
            "unit": "iter/sec",
            "range": "stddev: 0.000011109560649784075",
            "extra": "mean: 652.7685525636338 usec\nrounds: 1560"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 400.20164838612266,
            "unit": "iter/sec",
            "range": "stddev: 0.00012506536506402463",
            "extra": "mean: 2.498740332611473 msec\nrounds: 460"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 87.43863615575638,
            "unit": "iter/sec",
            "range": "stddev: 0.009046210352252629",
            "extra": "mean: 11.436591922804901 msec\nrounds: 285"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 52.09847907674673,
            "unit": "iter/sec",
            "range": "stddev: 0.0001337824624577852",
            "extra": "mean: 19.194418296297886 msec\nrounds: 54"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 62.11034098157249,
            "unit": "iter/sec",
            "range": "stddev: 0.00012976493553335945",
            "extra": "mean: 16.100378523065746 msec\nrounds: 65"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2122.362740643071,
            "unit": "iter/sec",
            "range": "stddev: 0.000010325359921845837",
            "extra": "mean: 471.17299076641456 usec\nrounds: 2166"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 8.979728549250924,
            "unit": "iter/sec",
            "range": "stddev: 0.0011987674840441072",
            "extra": "mean: 111.36194090003073 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 11.064320825711428,
            "unit": "iter/sec",
            "range": "stddev: 0.002319824500734376",
            "extra": "mean: 90.38060408336908 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1789.073082558167,
            "unit": "iter/sec",
            "range": "stddev: 0.000012548601974597684",
            "extra": "mean: 558.9486588049919 usec\nrounds: 1823"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1185.3576825370824,
            "unit": "iter/sec",
            "range": "stddev: 0.00001200113087966611",
            "extra": "mean: 843.6272145802002 usec\nrounds: 1207"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.209161390563515,
            "unit": "iter/sec",
            "range": "stddev: 0.3070158631233963",
            "extra": "mean: 452.66045490000124 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 6.710414272347055,
            "unit": "iter/sec",
            "range": "stddev: 0.0746170065445738",
            "extra": "mean: 149.02209601587487 msec\nrounds: 63"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.8337377600092024,
            "unit": "iter/sec",
            "range": "stddev: 0.5121861340507758",
            "extra": "mean: 545.3342467000198 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 7.993125815882481,
            "unit": "iter/sec",
            "range": "stddev: 0.042483428059299465",
            "extra": "mean: 125.1075014999742 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.3250477891716036,
            "unit": "iter/sec",
            "range": "stddev: 7.3509597343679625",
            "extra": "mean: 3.0764707015806425 sec\nrounds: 31"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.141701682914406,
            "unit": "iter/sec",
            "range": "stddev: 0.45397713179656257",
            "extra": "mean: 318.29883958694256 msec\nrounds: 46"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 8.55563659500088,
            "unit": "iter/sec",
            "range": "stddev: 0.06310555117477099",
            "extra": "mean: 116.88200976001099 msec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 27.777490909055693,
            "unit": "iter/sec",
            "range": "stddev: 0.010209332372252997",
            "extra": "mean: 36.00037178570335 msec\nrounds: 42"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.14192665122130774,
            "unit": "iter/sec",
            "range": "stddev: 7.892946143129369",
            "extra": "mean: 7.045893011599981 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 11.508575305973478,
            "unit": "iter/sec",
            "range": "stddev: 0.029266687652509088",
            "extra": "mean: 86.89172842106305 msec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.11555741588604386,
            "unit": "iter/sec",
            "range": "stddev: 10.631215364966051",
            "extra": "mean: 8.653706837699996 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.061865907586966,
            "unit": "iter/sec",
            "range": "stddev: 0.16764860522866076",
            "extra": "mean: 326.59823460005555 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "ezra@brooks.cx",
            "name": "Ezra Brooks",
            "username": "EzraBrooks"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "e3b5f67e777eee70c5e315e7579b133cab9d6f74",
          "message": "Don't install into CONDA_PREFIX in pixi build (#382)",
          "timestamp": "2026-10-16T16:51:21-04:00",
          "tree_id": "7e4db8fe5c6447f5e07d3d7346285dd78b13ed82",
          "url": "https://github.com/open-planning/roboplan/commit/e3b5f67e777eee70c5e315e7579b133cab9d6f74"
        },
        "date": 1792185421564,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 180.0099908116949,
            "unit": "iter/sec",
            "range": "stddev: 0.00004220040235230698",
            "extra": "mean: 5.5552472142842415 msec\nrounds: 182"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 216.6344259410212,
            "unit": "iter/sec",
            "range": "stddev: 0.000030429876162066577",
            "extra": "mean: 4.616071502283992 msec\nrounds: 219"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4874.87189139798,
            "unit": "iter/sec",
            "range": "stddev: 0.000008143032204707081",
            "extra": "mean: 205.13359576988336 usec\nrounds: 5012"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 83.96302998025818,
            "unit": "iter/sec",
            "range": "stddev: 0.008781915183117418",
            "extra": "mean: 11.910003727058504 msec\nrounds: 425"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 473.54614510163134,
            "unit": "iter/sec",
            "range": "stddev: 0.00009391640486180226",
            "extra": "mean: 2.111726619135253 msec\nrounds: 533"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 105.02157531344605,
            "unit": "iter/sec",
            "range": "stddev: 0.00007370070439024999",
            "extra": "mean: 9.52185298130801 msec\nrounds: 107"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 125.56673942249964,
            "unit": "iter/sec",
            "range": "stddev: 0.00004003476898437842",
            "extra": "mean: 7.963892385827256 msec\nrounds: 127"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1905.5842071046886,
            "unit": "iter/sec",
            "range": "stddev: 0.000011705229716168251",
            "extra": "mean: 524.7734507200721 usec\nrounds: 1948"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 511.9278776080101,
            "unit": "iter/sec",
            "range": "stddev: 0.00010210703586788613",
            "extra": "mean: 1.953400163852208 msec\nrounds: 592"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 110.34524865661984,
            "unit": "iter/sec",
            "range": "stddev: 0.0069459619940811955",
            "extra": "mean: 9.062465418079494 msec\nrounds: 354"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 67.92358187556452,
            "unit": "iter/sec",
            "range": "stddev: 0.00010691313342722001",
            "extra": "mean: 14.722427357143683 msec\nrounds: 70"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 78.9350067835205,
            "unit": "iter/sec",
            "range": "stddev: 0.00010864290994430293",
            "extra": "mean: 12.668650333336931 msec\nrounds: 81"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2772.7244229209823,
            "unit": "iter/sec",
            "range": "stddev: 0.000007388280552207186",
            "extra": "mean: 360.65610838690196 usec\nrounds: 2814"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 11.422771565265272,
            "unit": "iter/sec",
            "range": "stddev: 0.0008127584573419541",
            "extra": "mean: 87.5444277499895 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.346261425053298,
            "unit": "iter/sec",
            "range": "stddev: 0.000518198728513534",
            "extra": "mean: 69.70457113333168 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2295.5881665406414,
            "unit": "iter/sec",
            "range": "stddev: 0.000008294995267648136",
            "extra": "mean: 435.61820651260786 usec\nrounds: 2334"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1471.6582071805967,
            "unit": "iter/sec",
            "range": "stddev: 0.00000907796797903133",
            "extra": "mean: 679.505604712252 usec\nrounds: 1528"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.2080559951464678,
            "unit": "iter/sec",
            "range": "stddev: 0.27291006749568614",
            "extra": "mean: 311.71525731250324 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.835402738586875,
            "unit": "iter/sec",
            "range": "stddev: 0.06590419980868294",
            "extra": "mean: 127.62585834615963 msec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.3065606871392703,
            "unit": "iter/sec",
            "range": "stddev: 0.9426128639914215",
            "extra": "mean: 765.3681990000109 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 7.090820279333382,
            "unit": "iter/sec",
            "range": "stddev: 0.11580087738647257",
            "extra": "mean: 141.02740735293483 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.30015483093429257,
            "unit": "iter/sec",
            "range": "stddev: 5.467861885065701",
            "extra": "mean: 3.3316138770357213 sec\nrounds: 28"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.0608549664193445,
            "unit": "iter/sec",
            "range": "stddev: 0.4101092388718144",
            "extra": "mean: 246.25356193938376 msec\nrounds: 66"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 11.056192831029966,
            "unit": "iter/sec",
            "range": "stddev: 0.04796608272233079",
            "extra": "mean: 90.44704766666433 msec\nrounds: 33"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 35.82183637615266,
            "unit": "iter/sec",
            "range": "stddev: 0.007098480360795073",
            "extra": "mean: 27.915933440690964 msec\nrounds: 59"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.1803345946239169,
            "unit": "iter/sec",
            "range": "stddev: 7.401169483454586",
            "extra": "mean: 5.54524772179999 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 14.630708232083611,
            "unit": "iter/sec",
            "range": "stddev: 0.014651066141042743",
            "extra": "mean: 68.34939116666305 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.13123551653219975,
            "unit": "iter/sec",
            "range": "stddev: 9.634595415116626",
            "extra": "mean: 7.6198884755000105 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.059267602924055,
            "unit": "iter/sec",
            "range": "stddev: 0.10897222262735425",
            "extra": "mean: 246.34985860002416 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "7966037+eholum@users.noreply.github.com",
            "name": "Erik Holum",
            "username": "eholum"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "f52bf2f93ddf9328d570507356d43720afb83477",
          "message": "Pin tapi to >4 for macos (#383)",
          "timestamp": "2026-10-17T08:21:24-04:00",
          "tree_id": "01e146c9ab7c43c14f17809da34f2b4f3ba99daa",
          "url": "https://github.com/open-planning/roboplan/commit/f52bf2f93ddf9328d570507356d43720afb83477"
        },
        "date": 1792240319614,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 138.94680145587833,
            "unit": "iter/sec",
            "range": "stddev: 0.00013889467777475857",
            "extra": "mean: 7.196999063829071 msec\nrounds: 141"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 166.08689645784102,
            "unit": "iter/sec",
            "range": "stddev: 0.00006820259998613435",
            "extra": "mean: 6.020944585799018 msec\nrounds: 169"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3370.33429350014,
            "unit": "iter/sec",
            "range": "stddev: 0.00004492937046642062",
            "extra": "mean: 296.7064726868639 usec\nrounds: 3588"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 66.28482919213984,
            "unit": "iter/sec",
            "range": "stddev: 0.011496820721103187",
            "extra": "mean: 15.086408340908596 msec\nrounds: 352"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 400.1186886298215,
            "unit": "iter/sec",
            "range": "stddev: 0.0001108323663054751",
            "extra": "mean: 2.4992584161075557 msec\nrounds: 447"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 80.38656384935207,
            "unit": "iter/sec",
            "range": "stddev: 0.00030331937226146826",
            "extra": "mean: 12.439889853658176 msec\nrounds: 82"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 93.72573756494502,
            "unit": "iter/sec",
            "range": "stddev: 0.0007094970084987034",
            "extra": "mean: 10.669427907217841 msec\nrounds: 97"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1395.346989121477,
            "unit": "iter/sec",
            "range": "stddev: 0.000024703262566697002",
            "extra": "mean: 716.6676158663653 usec\nrounds: 1437"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 428.3166128287574,
            "unit": "iter/sec",
            "range": "stddev: 0.00012811338372433717",
            "extra": "mean: 2.33472148884359 msec\nrounds: 493"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 88.94863090133593,
            "unit": "iter/sec",
            "range": "stddev: 0.009004112965473253",
            "extra": "mean: 11.242443979932926 msec\nrounds: 299"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 49.93534136456185,
            "unit": "iter/sec",
            "range": "stddev: 0.0006529035747452331",
            "extra": "mean: 20.0258969433957 msec\nrounds: 53"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 58.415279388533314,
            "unit": "iter/sec",
            "range": "stddev: 0.00015480288313051875",
            "extra": "mean: 17.118808819671518 msec\nrounds: 61"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1976.7900907119986,
            "unit": "iter/sec",
            "range": "stddev: 0.000015965192736418727",
            "extra": "mean: 505.8706054317689 usec\nrounds: 2025"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 8.68167900400653,
            "unit": "iter/sec",
            "range": "stddev: 0.001176953675016998",
            "extra": "mean: 115.18509260000371 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 10.733066856327008,
            "unit": "iter/sec",
            "range": "stddev: 0.0013300840355415797",
            "extra": "mean: 93.17001500000092 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1651.9642866085042,
            "unit": "iter/sec",
            "range": "stddev: 0.000021978896869839756",
            "extra": "mean: 605.3399629195422 usec\nrounds: 1699"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1080.1097954566653,
            "unit": "iter/sec",
            "range": "stddev: 0.000025285892846211775",
            "extra": "mean: 925.8318035873424 usec\nrounds: 1115"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.5623812601812577,
            "unit": "iter/sec",
            "range": "stddev: 0.2203756061787336",
            "extra": "mean: 390.26198620000133 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.465250396202745,
            "unit": "iter/sec",
            "range": "stddev: 0.07355498444870028",
            "extra": "mean: 133.95397969620112 msec\nrounds: 79"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 0.6702241241843615,
            "unit": "iter/sec",
            "range": "stddev: 2.0440279006762294",
            "extra": "mean: 1.4920382061999988 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 5.3002437194478,
            "unit": "iter/sec",
            "range": "stddev: 0.11518720966643863",
            "extra": "mean: 188.67056930434583 msec\nrounds: 23"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 1.2074752907795838,
            "unit": "iter/sec",
            "range": "stddev: 2.6516539356064746",
            "extra": "mean: 828.174296928568 msec\nrounds: 14"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.197897962957973,
            "unit": "iter/sec",
            "range": "stddev: 0.40881220553182845",
            "extra": "mean: 238.2144608620663 msec\nrounds: 58"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 8.668874657937899,
            "unit": "iter/sec",
            "range": "stddev: 0.07029626388354507",
            "extra": "mean: 115.35522653846678 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 28.7213306624731,
            "unit": "iter/sec",
            "range": "stddev: 0.010741365538648762",
            "extra": "mean: 34.81732833871052 msec\nrounds: 62"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.1529644053976675,
            "unit": "iter/sec",
            "range": "stddev: 6.152310369111028",
            "extra": "mean: 6.537468618272737 sec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 12.524382596967259,
            "unit": "iter/sec",
            "range": "stddev: 0.030307739669159624",
            "extra": "mean: 79.8442551764705 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.14896125831860194,
            "unit": "iter/sec",
            "range": "stddev: 4.706589642757536",
            "extra": "mean: 6.713154892000011 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.215618436763906,
            "unit": "iter/sec",
            "range": "stddev: 0.10691404354633019",
            "extra": "mean: 310.982170200009 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "andrew.hoelscher@pal-robotics.com",
            "name": "Andrew Hoelscher",
            "username": "andrewhoelscher"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "71bf5c1d4940855a51b199f624bd99767a7aaa11",
          "message": "Add bimanual pick-and-place example for TiagoPro (#381)",
          "timestamp": "2026-10-19T08:51:38-04:00",
          "tree_id": "fd7bd8031514054829492fac2a744409cc7527d8",
          "url": "https://github.com/open-planning/roboplan/commit/71bf5c1d4940855a51b199f624bd99767a7aaa11"
        },
        "date": 1792415282152,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 181.36940830979574,
            "unit": "iter/sec",
            "range": "stddev: 0.000036249719761539186",
            "extra": "mean: 5.513608989074427 msec\nrounds: 183"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 217.43295027767513,
            "unit": "iter/sec",
            "range": "stddev: 0.00003663495594836182",
            "extra": "mean: 4.59911894091001 msec\nrounds: 220"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4745.483026192582,
            "unit": "iter/sec",
            "range": "stddev: 0.000027770649459163217",
            "extra": "mean: 210.72670463270512 usec\nrounds: 4943"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 83.14628487959594,
            "unit": "iter/sec",
            "range": "stddev: 0.008961576389008269",
            "extra": "mean: 12.02699557109616 msec\nrounds: 429"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 476.90235947880325,
            "unit": "iter/sec",
            "range": "stddev: 0.0000926010048916303",
            "extra": "mean: 2.096865280962081 msec\nrounds: 541"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 105.61770890667522,
            "unit": "iter/sec",
            "range": "stddev: 0.00006934584112293833",
            "extra": "mean: 9.46810918691305 msec\nrounds: 107"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 126.2281486056928,
            "unit": "iter/sec",
            "range": "stddev: 0.00004384901742588328",
            "extra": "mean: 7.9221632500035 msec\nrounds: 128"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1951.2150388220161,
            "unit": "iter/sec",
            "range": "stddev: 0.0000072663138909614675",
            "extra": "mean: 512.5011749620986 usec\nrounds: 1989"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 515.3388540759485,
            "unit": "iter/sec",
            "range": "stddev: 0.00010151968728456125",
            "extra": "mean: 1.940470803027447 msec\nrounds: 594"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 112.79434315991726,
            "unit": "iter/sec",
            "range": "stddev: 0.006935079144783875",
            "extra": "mean: 8.865692835164815 msec\nrounds: 364"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 63.65090774416027,
            "unit": "iter/sec",
            "range": "stddev: 0.00012974496317959212",
            "extra": "mean: 15.710695030767194 msec\nrounds: 65"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 73.93123118315687,
            "unit": "iter/sec",
            "range": "stddev: 0.00012714521080280848",
            "extra": "mean: 13.526083415581228 msec\nrounds: 77"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2765.0664860299808,
            "unit": "iter/sec",
            "range": "stddev: 0.000008170286769320507",
            "extra": "mean: 361.6549565995345 usec\nrounds: 2811"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 11.500380439292616,
            "unit": "iter/sec",
            "range": "stddev: 0.0006974427033783768",
            "extra": "mean: 86.95364516667325 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.278151665510824,
            "unit": "iter/sec",
            "range": "stddev: 0.0005274179477762217",
            "extra": "mean: 70.03707646666348 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2302.102170200621,
            "unit": "iter/sec",
            "range": "stddev: 0.000008009870464842748",
            "extra": "mean: 434.3855858981502 usec\nrounds: 2340"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1508.037840705024,
            "unit": "iter/sec",
            "range": "stddev: 0.000013349884038170524",
            "extra": "mean: 663.1133337691906 usec\nrounds: 1531"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.565284345019201,
            "unit": "iter/sec",
            "range": "stddev: 0.19095003727166338",
            "extra": "mean: 280.4825374999969 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 9.695290701247126,
            "unit": "iter/sec",
            "range": "stddev: 0.059789821538531955",
            "extra": "mean: 103.1428588181856 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.3301332878510217,
            "unit": "iter/sec",
            "range": "stddev: 0.7715905772307967",
            "extra": "mean: 751.80435609999 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 10.096623097875781,
            "unit": "iter/sec",
            "range": "stddev: 0.06645437509411896",
            "extra": "mean: 99.04301570001053 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.38793731065451803,
            "unit": "iter/sec",
            "range": "stddev: 4.4063347680505425",
            "extra": "mean: 2.5777360736785675 sec\nrounds: 28"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 2.7550333577092903,
            "unit": "iter/sec",
            "range": "stddev: 0.5922393392475489",
            "extra": "mean: 362.9720116461543 msec\nrounds: 65"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 11.659583719191527,
            "unit": "iter/sec",
            "range": "stddev: 0.04476827046958995",
            "extra": "mean: 85.7663553076953 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 36.34560542602842,
            "unit": "iter/sec",
            "range": "stddev: 0.007954619484909501",
            "extra": "mean: 27.513642661290305 msec\nrounds: 62"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.2525939713870518,
            "unit": "iter/sec",
            "range": "stddev: 5.847775877631203",
            "extra": "mean: 3.958922671466659 sec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 15.388818634448059,
            "unit": "iter/sec",
            "range": "stddev: 0.011440046048037547",
            "extra": "mean: 64.9822461200165 msec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.16691626869249107,
            "unit": "iter/sec",
            "range": "stddev: 7.479184977308306",
            "extra": "mean: 5.991027764000012 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.4682239428705697,
            "unit": "iter/sec",
            "range": "stddev: 0.1070338527788674",
            "extra": "mean: 288.3320155999854 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "cb6379e9e681096fe3400c119f39cbb5dc15ebb3",
          "message": "Revert tapi pin and instead re-lock the project (#385)",
          "timestamp": "2026-10-20T09:18:17-04:00",
          "tree_id": "358affb9f65829bbf4318915882f58f696350a39",
          "url": "https://github.com/open-planning/roboplan/commit/cb6379e9e681096fe3400c119f39cbb5dc15ebb3"
        },
        "date": 1792503805458,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 178.71974171620207,
            "unit": "iter/sec",
            "range": "stddev: 0.00039692148608203406",
            "extra": "mean: 5.595352759562228 msec\nrounds: 183"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 217.33831567725917,
            "unit": "iter/sec",
            "range": "stddev: 0.000025226827396937424",
            "extra": "mean: 4.601121513635772 msec\nrounds: 220"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4778.890838040059,
            "unit": "iter/sec",
            "range": "stddev: 0.000006102006266315264",
            "extra": "mean: 209.2535765914512 usec\nrounds: 4870"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 84.01373639568368,
            "unit": "iter/sec",
            "range": "stddev: 0.008886312033563784",
            "extra": "mean: 11.9028154549662 msec\nrounds: 433"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 472.0941239600133,
            "unit": "iter/sec",
            "range": "stddev: 0.00009043254366806847",
            "extra": "mean: 2.1182216622647494 msec\nrounds: 530"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 106.4961209912222,
            "unit": "iter/sec",
            "range": "stddev: 0.00004515912728360541",
            "extra": "mean: 9.390013370368896 msec\nrounds: 108"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 126.06900123415213,
            "unit": "iter/sec",
            "range": "stddev: 0.00005905997138860593",
            "extra": "mean: 7.932164054688329 msec\nrounds: 128"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1933.742009972987,
            "unit": "iter/sec",
            "range": "stddev: 0.00004192395605727129",
            "extra": "mean: 517.1320656233606 usec\nrounds: 1981"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 506.811627794627,
            "unit": "iter/sec",
            "range": "stddev: 0.000118942261430818",
            "extra": "mean: 1.9731196862066187 msec\nrounds: 580"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 113.13152498498717,
            "unit": "iter/sec",
            "range": "stddev: 0.006848450025556712",
            "extra": "mean: 8.839269161559544 msec\nrounds: 359"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 65.6449419611499,
            "unit": "iter/sec",
            "range": "stddev: 0.0017270008518149233",
            "extra": "mean: 15.233466130441883 msec\nrounds: 69"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 78.71371763778872,
            "unit": "iter/sec",
            "range": "stddev: 0.0002115103721216734",
            "extra": "mean: 12.70426591463547 msec\nrounds: 82"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2731.3928376678937,
            "unit": "iter/sec",
            "range": "stddev: 0.000006301366957050336",
            "extra": "mean: 366.11357627115103 usec\nrounds: 2773"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 11.515942489406594,
            "unit": "iter/sec",
            "range": "stddev: 0.0005950746577717984",
            "extra": "mean: 86.83614049999733 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.287094759235917,
            "unit": "iter/sec",
            "range": "stddev: 0.0005304373970810253",
            "extra": "mean: 69.9932363333384 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2273.1953528075687,
            "unit": "iter/sec",
            "range": "stddev: 0.00000839651172563495",
            "extra": "mean: 439.9093983563375 usec\nrounds: 2312"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1498.5641272823975,
            "unit": "iter/sec",
            "range": "stddev: 0.000009842352363282204",
            "extra": "mean: 667.3054437873614 usec\nrounds: 1521"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.7430744764015547,
            "unit": "iter/sec",
            "range": "stddev: 0.2969815909041785",
            "extra": "mean: 364.5544474285763 msec\nrounds: 14"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 8.089846344783094,
            "unit": "iter/sec",
            "range": "stddev: 0.07661223841402422",
            "extra": "mean: 123.61174210000551 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.4817931780858067,
            "unit": "iter/sec",
            "range": "stddev: 0.38160920754812",
            "extra": "mean: 402.9344624000032 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 7.903553377407237,
            "unit": "iter/sec",
            "range": "stddev: 0.0799524238976816",
            "extra": "mean: 126.52536805262271 msec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.549341698195495,
            "unit": "iter/sec",
            "range": "stddev: 3.8043521236986724",
            "extra": "mean: 1.8203606303414612 sec\nrounds: 41"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.234229169079569,
            "unit": "iter/sec",
            "range": "stddev: 0.5335566321284081",
            "extra": "mean: 309.1926847857199 msec\nrounds: 28"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 9.786962985695347,
            "unit": "iter/sec",
            "range": "stddev: 0.06596308169963226",
            "extra": "mean: 102.17674282222207 msec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 36.4714826113829,
            "unit": "iter/sec",
            "range": "stddev: 0.007812195904914948",
            "extra": "mean: 27.41868244445582 msec\nrounds: 54"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.19510388036691126,
            "unit": "iter/sec",
            "range": "stddev: 5.671624274388343",
            "extra": "mean: 5.1254746862000164 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 15.82711398849958,
            "unit": "iter/sec",
            "range": "stddev: 0.011191882921318069",
            "extra": "mean: 63.182712952382076 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.3841002271894898,
            "unit": "iter/sec",
            "range": "stddev: 4.176032664792374",
            "extra": "mean: 2.60348713489999 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.496824491389253,
            "unit": "iter/sec",
            "range": "stddev: 0.08552386069797448",
            "extra": "mean: 222.37914819999105 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "91ce8fc4f42b666d49142549b5d44f6fe31759a8",
          "message": "Fix lighting in MuJoCo example (#389)",
          "timestamp": "2026-10-20T09:47:47-04:00",
          "tree_id": "1ddd876fe96db94fb6e4452236752c38dea876eb",
          "url": "https://github.com/open-planning/roboplan/commit/91ce8fc4f42b666d49142549b5d44f6fe31759a8"
        },
        "date": 1792504915815,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 140.3894048744788,
            "unit": "iter/sec",
            "range": "stddev: 0.00005768212019482547",
            "extra": "mean: 7.123044654930285 msec\nrounds: 142"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 167.63168497173996,
            "unit": "iter/sec",
            "range": "stddev: 0.00009683423916681931",
            "extra": "mean: 5.9654593352598235 msec\nrounds: 173"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3374.0202021856758,
            "unit": "iter/sec",
            "range": "stddev: 0.000015188711201736706",
            "extra": "mean: 296.3823391905609 usec\nrounds: 3756"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 67.12143719429812,
            "unit": "iter/sec",
            "range": "stddev: 0.011415895137695775",
            "extra": "mean: 14.898369906849203 msec\nrounds: 365"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 395.38448352723486,
            "unit": "iter/sec",
            "range": "stddev: 0.00011647726606736615",
            "extra": "mean: 2.529183722838527 msec\nrounds: 451"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 79.92257795284074,
            "unit": "iter/sec",
            "range": "stddev: 0.00019119797804204256",
            "extra": "mean: 12.51210891357961 msec\nrounds: 81"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 92.76184692459309,
            "unit": "iter/sec",
            "range": "stddev: 0.00017985245137321846",
            "extra": "mean: 10.780294195876767 msec\nrounds: 97"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1382.7355189541597,
            "unit": "iter/sec",
            "range": "stddev: 0.000025399422619986822",
            "extra": "mean: 723.2041025143809 usec\nrounds: 1551"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 430.497258920201,
            "unit": "iter/sec",
            "range": "stddev: 0.0001199223129682773",
            "extra": "mean: 2.322895162000009 msec\nrounds: 500"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 88.30805587541778,
            "unit": "iter/sec",
            "range": "stddev: 0.009377696123014177",
            "extra": "mean: 11.323995190322936 msec\nrounds: 310"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 49.768054831964115,
            "unit": "iter/sec",
            "range": "stddev: 0.00016230061066788994",
            "extra": "mean: 20.093210461537634 msec\nrounds: 52"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 58.998152279418235,
            "unit": "iter/sec",
            "range": "stddev: 0.00016159599916011863",
            "extra": "mean: 16.949683360657627 msec\nrounds: 61"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1922.587760004386,
            "unit": "iter/sec",
            "range": "stddev: 0.00004567802044217588",
            "extra": "mean: 520.1323033481284 usec\nrounds: 2001"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 8.812045486700388,
            "unit": "iter/sec",
            "range": "stddev: 0.0012432754899796056",
            "extra": "mean: 113.48103019999769 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 10.80105066297296,
            "unit": "iter/sec",
            "range": "stddev: 0.0011964106808257553",
            "extra": "mean: 92.58358572727522 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1609.5697264506248,
            "unit": "iter/sec",
            "range": "stddev: 0.000018538177346021157",
            "extra": "mean: 621.2840509899315 usec\nrounds: 1667"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1066.4860134116109,
            "unit": "iter/sec",
            "range": "stddev: 0.00002301927227598262",
            "extra": "mean: 937.658804170411 usec\nrounds: 1103"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.5532307584129477,
            "unit": "iter/sec",
            "range": "stddev: 0.3249396828832024",
            "extra": "mean: 391.6606427777746 msec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.757311779546748,
            "unit": "iter/sec",
            "range": "stddev: 0.0901487672238775",
            "extra": "mean: 128.9106366250022 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.8429783625657892,
            "unit": "iter/sec",
            "range": "stddev: 0.275746361943671",
            "extra": "mean: 542.5999677000021 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.093922424583388,
            "unit": "iter/sec",
            "range": "stddev: 0.12442114995091681",
            "extra": "mean: 164.09792089999655 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.5822780923433257,
            "unit": "iter/sec",
            "range": "stddev: 4.407256541802651",
            "extra": "mean: 1.7173924507027045 sec\nrounds: 37"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.554738367877145,
            "unit": "iter/sec",
            "range": "stddev: 0.4577806296571095",
            "extra": "mean: 219.55157886842053 msec\nrounds: 38"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 7.429574522274721,
            "unit": "iter/sec",
            "range": "stddev: 0.07084808257451791",
            "extra": "mean: 134.59720970587009 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 26.834574817046047,
            "unit": "iter/sec",
            "range": "stddev: 0.010606990442591861",
            "extra": "mean: 37.26535660869771 msec\nrounds: 46"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.16600730238406589,
            "unit": "iter/sec",
            "range": "stddev: 6.888590269180045",
            "extra": "mean: 6.023831395600007 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 13.126582209691954,
            "unit": "iter/sec",
            "range": "stddev: 0.019678760669495164",
            "extra": "mean: 76.18129258823019 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.18983487932344387,
            "unit": "iter/sec",
            "range": "stddev: 4.831160643851017",
            "extra": "mean: 5.267735853199997 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.144907104727305,
            "unit": "iter/sec",
            "range": "stddev: 0.13733518748861034",
            "extra": "mean: 317.97441600002685 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "d61fc01451a5b29000b49d37740d4b85817d05b5",
          "message": "Update pixi for latest ROS Kilted version (#390)",
          "timestamp": "2026-10-21T09:37:29-04:00",
          "tree_id": "51e861a95fc0dd8191858b9f53f8a8059f63dbb6",
          "url": "https://github.com/open-planning/roboplan/commit/d61fc01451a5b29000b49d37740d4b85817d05b5"
        },
        "date": 1792590623761,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 235.95849370616583,
            "unit": "iter/sec",
            "range": "stddev: 0.00013845894259942724",
            "extra": "mean: 4.238033496032057 msec\nrounds: 252"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 283.668590110941,
            "unit": "iter/sec",
            "range": "stddev: 0.00009777667814482929",
            "extra": "mean: 3.5252404914090287 msec\nrounds: 291"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5671.831017652923,
            "unit": "iter/sec",
            "range": "stddev: 0.000036164658195186696",
            "extra": "mean: 176.3099071336249 usec\nrounds: 6224"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 106.58480029291867,
            "unit": "iter/sec",
            "range": "stddev: 0.006991970028355485",
            "extra": "mean: 9.382200813359674 msec\nrounds: 509"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 615.1889345520999,
            "unit": "iter/sec",
            "range": "stddev: 0.00007509215996392753",
            "extra": "mean: 1.625516884057853 msec\nrounds: 690"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 136.08679031344118,
            "unit": "iter/sec",
            "range": "stddev: 0.0003028246164065399",
            "extra": "mean: 7.348251786207576 msec\nrounds: 145"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 159.637419239197,
            "unit": "iter/sec",
            "range": "stddev: 0.00021947902394933315",
            "extra": "mean: 6.264195479767957 msec\nrounds: 173"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2470.307793382145,
            "unit": "iter/sec",
            "range": "stddev: 0.000022349365495815226",
            "extra": "mean: 404.8078553931456 usec\nrounds: 2531"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 646.465629333427,
            "unit": "iter/sec",
            "range": "stddev: 0.00009399733384305714",
            "extra": "mean: 1.5468726481732733 msec\nrounds: 739"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 143.56982225496333,
            "unit": "iter/sec",
            "range": "stddev: 0.00535069686171225",
            "extra": "mean: 6.965252058500957 msec\nrounds: 547"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 91.58866127364405,
            "unit": "iter/sec",
            "range": "stddev: 0.00030317954391667477",
            "extra": "mean: 10.918382102040445 msec\nrounds: 98"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 104.13763849538937,
            "unit": "iter/sec",
            "range": "stddev: 0.0006339361826189767",
            "extra": "mean: 9.602675981982005 msec\nrounds: 111"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3386.174073184652,
            "unit": "iter/sec",
            "range": "stddev: 0.000032542802918486094",
            "extra": "mean: 295.3185448790331 usec\nrounds: 3632"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 14.98774337006372,
            "unit": "iter/sec",
            "range": "stddev: 0.0025518592861964967",
            "extra": "mean: 66.72118512499914 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 19.274799314988964,
            "unit": "iter/sec",
            "range": "stddev: 0.0011279603910803416",
            "extra": "mean: 51.881214619046865 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2837.4083669259244,
            "unit": "iter/sec",
            "range": "stddev: 0.000008406334365501353",
            "extra": "mean: 352.4342888589596 usec\nrounds: 2953"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1884.476822604405,
            "unit": "iter/sec",
            "range": "stddev: 0.000012575096070679299",
            "extra": "mean: 530.6512598111815 usec\nrounds: 2013"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 4.396245235178993,
            "unit": "iter/sec",
            "range": "stddev: 0.17445634883398325",
            "extra": "mean: 227.46683738157864 msec\nrounds: 76"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 10.241577644737955,
            "unit": "iter/sec",
            "range": "stddev: 0.06143835762188558",
            "extra": "mean: 97.64120672500027 msec\nrounds: 40"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.2153334037472465,
            "unit": "iter/sec",
            "range": "stddev: 0.23351072146701055",
            "extra": "mean: 451.3993236000033 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 9.018227468208776,
            "unit": "iter/sec",
            "range": "stddev: 0.06352836457823942",
            "extra": "mean: 110.88653546666667 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.5068129995288086,
            "unit": "iter/sec",
            "range": "stddev: 3.968260159586798",
            "extra": "mean: 1.9731143457837792 sec\nrounds: 37"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.617112028367153,
            "unit": "iter/sec",
            "range": "stddev: 0.5245874802156458",
            "extra": "mean: 216.58560456321683 msec\nrounds: 87"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 13.227546387362224,
            "unit": "iter/sec",
            "range": "stddev: 0.04959839543804605",
            "extra": "mean: 75.59981048000054 msec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 45.200357826002616,
            "unit": "iter/sec",
            "range": "stddev: 0.005305230331456617",
            "extra": "mean: 22.12371866279177 msec\nrounds: 86"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.13280122358634192,
            "unit": "iter/sec",
            "range": "stddev: 9.51713484088537",
            "extra": "mean: 7.530051101899983 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 17.56117567009489,
            "unit": "iter/sec",
            "range": "stddev: 0.016410683358795287",
            "extra": "mean: 56.94379572222551 msec\nrounds: 36"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.13470099878360992,
            "unit": "iter/sec",
            "range": "stddev: 9.37345386508896",
            "extra": "mean: 7.423849927100003 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.287979260261909,
            "unit": "iter/sec",
            "range": "stddev: 0.10415550123592905",
            "extra": "mean: 189.1081546999999 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "fad7f0793c952eb376e91d6de382eef8fb863e3f",
          "message": "Upgrade to ProxSuite 0.8 (#386)",
          "timestamp": "2026-10-27T20:59:11-05:00",
          "tree_id": "57cd1415504af7a2c1d689a2016316ab5676d55b",
          "url": "https://github.com/open-planning/roboplan/commit/fad7f0793c952eb376e91d6de382eef8fb863e3f"
        },
        "date": 1793153476960,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 179.28946193294988,
            "unit": "iter/sec",
            "range": "stddev: 0.00004121930150861605",
            "extra": "mean: 5.577572653846085 msec\nrounds: 182"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 211.39137462199744,
            "unit": "iter/sec",
            "range": "stddev: 0.00009814595728352752",
            "extra": "mean: 4.730561981481811 msec\nrounds: 216"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4718.215784898253,
            "unit": "iter/sec",
            "range": "stddev: 0.00000779984685481422",
            "extra": "mean: 211.9445242841017 usec\nrounds: 4818"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 83.6377533412425,
            "unit": "iter/sec",
            "range": "stddev: 0.008871506619562226",
            "extra": "mean: 11.95632307242872 msec\nrounds: 428"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 472.2025637512115,
            "unit": "iter/sec",
            "range": "stddev: 0.00009162029353162053",
            "extra": "mean: 2.1177352195124213 msec\nrounds: 533"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 105.43164107994998,
            "unit": "iter/sec",
            "range": "stddev: 0.0003132893521609546",
            "extra": "mean: 9.484818691588885 msec\nrounds: 107"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 125.7694217036894,
            "unit": "iter/sec",
            "range": "stddev: 0.00003984863520618333",
            "extra": "mean: 7.951058265625033 msec\nrounds: 128"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1950.5134631078263,
            "unit": "iter/sec",
            "range": "stddev: 0.000008687700995093561",
            "extra": "mean: 512.685515334338 usec\nrounds: 1989"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 507.29395588839066,
            "unit": "iter/sec",
            "range": "stddev: 0.00011255571647834342",
            "extra": "mean: 1.9712436712335073 msec\nrounds: 584"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 110.61761330030872,
            "unit": "iter/sec",
            "range": "stddev: 0.006995098826915621",
            "extra": "mean: 9.040151655461628 msec\nrounds: 357"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 67.62706806050818,
            "unit": "iter/sec",
            "range": "stddev: 0.0007278250280358499",
            "extra": "mean: 14.78697847887279 msec\nrounds: 71"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 79.48191854535594,
            "unit": "iter/sec",
            "range": "stddev: 0.0001246478347226198",
            "extra": "mean: 12.581477879517406 msec\nrounds: 83"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2712.7251089593633,
            "unit": "iter/sec",
            "range": "stddev: 0.000008006141436181144",
            "extra": "mean: 368.6330018096131 usec\nrounds: 2763"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 11.331763289828977,
            "unit": "iter/sec",
            "range": "stddev: 0.0006967851390556733",
            "extra": "mean: 88.24751933333867 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.164985025612237,
            "unit": "iter/sec",
            "range": "stddev: 0.0005035204759212054",
            "extra": "mean: 70.59661540000661 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2276.227096128529,
            "unit": "iter/sec",
            "range": "stddev: 0.000007943154418939988",
            "extra": "mean: 439.3234759839333 usec\nrounds: 2311"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1499.3990681687499,
            "unit": "iter/sec",
            "range": "stddev: 0.00001087010384397655",
            "extra": "mean: 666.9338545216802 usec\nrounds: 1526"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.0870471392471246,
            "unit": "iter/sec",
            "range": "stddev: 0.32666984186024817",
            "extra": "mean: 479.1458617272714 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 10.069517179353758,
            "unit": "iter/sec",
            "range": "stddev: 0.05277871732208486",
            "extra": "mean: 99.30962748148148 msec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.8361396500253075,
            "unit": "iter/sec",
            "range": "stddev: 0.5029556129760963",
            "extra": "mean: 544.6208843571441 msec\nrounds: 14"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.155653727860474,
            "unit": "iter/sec",
            "range": "stddev: 0.07817338524718535",
            "extra": "mean: 162.45228276470496 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.26116458875894055,
            "unit": "iter/sec",
            "range": "stddev: 5.742473105311013",
            "extra": "mean: 3.8290030235416688 sec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 7.121900698524208,
            "unit": "iter/sec",
            "range": "stddev: 0.31575248906137465",
            "extra": "mean: 140.41195494444605 msec\nrounds: 54"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 9.674012292535036,
            "unit": "iter/sec",
            "range": "stddev: 0.05168208647803871",
            "extra": "mean: 103.36972600000222 msec\nrounds: 29"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 37.33998474255816,
            "unit": "iter/sec",
            "range": "stddev: 0.0070736723590231546",
            "extra": "mean: 26.780942919354022 msec\nrounds: 62"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.15906814616407705,
            "unit": "iter/sec",
            "range": "stddev: 3.8686661131962636",
            "extra": "mean: 6.286613782300014 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 15.849813758349388,
            "unit": "iter/sec",
            "range": "stddev: 0.015094608111976314",
            "extra": "mean: 63.092223999996115 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.16104978829282607,
            "unit": "iter/sec",
            "range": "stddev: 7.955449066917268",
            "extra": "mean: 6.209259947500004 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.355407305853565,
            "unit": "iter/sec",
            "range": "stddev: 0.09037573149181521",
            "extra": "mean: 229.5996515999832 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "c0f014508237bfbd5abbf55aff4b8059902c17e0",
          "message": "Depend on libcereal-dev in OInK (#391)",
          "timestamp": "2026-10-27T22:19:49-05:00",
          "tree_id": "e0b2734b292721e03afc5629157480f6ba0f93bf",
          "url": "https://github.com/open-planning/roboplan/commit/c0f014508237bfbd5abbf55aff4b8059902c17e0"
        },
        "date": 1793158540675,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 138.61312468571145,
            "unit": "iter/sec",
            "range": "stddev: 0.000052399548062147116",
            "extra": "mean: 7.214324056739789 msec\nrounds: 141"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 168.2097382053766,
            "unit": "iter/sec",
            "range": "stddev: 0.00004560511282399468",
            "extra": "mean: 5.944959017646437 msec\nrounds: 170"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3651.9522620763696,
            "unit": "iter/sec",
            "range": "stddev: 0.000007595864377360893",
            "extra": "mean: 273.8261423580153 usec\nrounds: 3723"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 65.08628397024333,
            "unit": "iter/sec",
            "range": "stddev: 0.011301671080739057",
            "extra": "mean: 15.364220216615655 msec\nrounds: 337"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 369.96399914035396,
            "unit": "iter/sec",
            "range": "stddev: 0.00011415072211752133",
            "extra": "mean: 2.7029657002400063 msec\nrounds: 417"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 82.44102601813086,
            "unit": "iter/sec",
            "range": "stddev: 0.00004447044726125009",
            "extra": "mean: 12.129883000001417 msec\nrounds: 84"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 98.07734488868904,
            "unit": "iter/sec",
            "range": "stddev: 0.0003589926394611206",
            "extra": "mean: 10.19603458000347 msec\nrounds: 100"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1500.8003553873189,
            "unit": "iter/sec",
            "range": "stddev: 0.000010311829333723894",
            "extra": "mean: 666.3111428581219 usec\nrounds: 1533"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 397.5151735523782,
            "unit": "iter/sec",
            "range": "stddev: 0.00012483404464990453",
            "extra": "mean: 2.515627242762938 msec\nrounds: 449"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 84.27379672302293,
            "unit": "iter/sec",
            "range": "stddev: 0.009153545370784647",
            "extra": "mean: 11.866084582454892 msec\nrounds: 285"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 50.55642822973134,
            "unit": "iter/sec",
            "range": "stddev: 0.0001608173002615183",
            "extra": "mean: 19.779878346151 msec\nrounds: 52"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 59.41121084385796,
            "unit": "iter/sec",
            "range": "stddev: 0.00011607725248068963",
            "extra": "mean: 16.831840081969677 msec\nrounds: 61"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2061.2549906028507,
            "unit": "iter/sec",
            "range": "stddev: 0.000023914004823897763",
            "extra": "mean: 485.1413360108019 usec\nrounds: 2116"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 8.936738913745552,
            "unit": "iter/sec",
            "range": "stddev: 0.0010406847702840612",
            "extra": "mean: 111.8976406999991 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 11.141157502777435,
            "unit": "iter/sec",
            "range": "stddev: 0.0009086778886381214",
            "extra": "mean: 89.75728058334198 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1757.9523435515903,
            "unit": "iter/sec",
            "range": "stddev: 0.000011991085613431643",
            "extra": "mean: 568.8436342817465 usec\nrounds: 1791"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1151.564224497118,
            "unit": "iter/sec",
            "range": "stddev: 0.00007660084528449224",
            "extra": "mean: 868.3840455678402 usec\nrounds: 1185"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.6027360237654946,
            "unit": "iter/sec",
            "range": "stddev: 0.31428868597677806",
            "extra": "mean: 384.2110728360594 msec\nrounds: 61"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 6.826730276500979,
            "unit": "iter/sec",
            "range": "stddev: 0.06065320711185913",
            "extra": "mean: 146.48301009374975 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.2529644108964924,
            "unit": "iter/sec",
            "range": "stddev: 0.6687111785822518",
            "extra": "mean: 798.1072656999913 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 4.909374129367636,
            "unit": "iter/sec",
            "range": "stddev: 0.13137093907338204",
            "extra": "mean: 203.69195209997315 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.2874195604634108,
            "unit": "iter/sec",
            "range": "stddev: 6.175206344491081",
            "extra": "mean: 3.479234323466661 sec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 2.886858978280991,
            "unit": "iter/sec",
            "range": "stddev: 0.5443781303638888",
            "extra": "mean: 346.3972461153818 msec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 8.289112604192866,
            "unit": "iter/sec",
            "range": "stddev: 0.07136603903106631",
            "extra": "mean: 120.64017558335156 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 25.78488474595912,
            "unit": "iter/sec",
            "range": "stddev: 0.012804652382956331",
            "extra": "mean: 38.782411085111214 msec\nrounds: 47"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.2580081192162221,
            "unit": "iter/sec",
            "range": "stddev: 5.741150181175795",
            "extra": "mean: 3.8758470200000033 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 11.312487279620216,
            "unit": "iter/sec",
            "range": "stddev: 0.019338190390518702",
            "extra": "mean: 88.39788945456141 msec\nrounds: 22"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.22454668809101241,
            "unit": "iter/sec",
            "range": "stddev: 5.121626014971827",
            "extra": "mean: 4.453416830599986 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 2.5812582351008513,
            "unit": "iter/sec",
            "range": "stddev: 0.23968166173336855",
            "extra": "mean: 387.407965000034 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "ec4d52795f1a1e620d3383174ab57de2339a6af2",
          "message": "Enable constraint projection in path shortcutting (#387)",
          "timestamp": "2026-10-30T17:27:47-05:00",
          "tree_id": "4f3f762302c5362fa0122da87caafdb03fec2761",
          "url": "https://github.com/open-planning/roboplan/commit/ec4d52795f1a1e620d3383174ab57de2339a6af2"
        },
        "date": 1793400222360,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 165.08739045941778,
            "unit": "iter/sec",
            "range": "stddev: 0.00015647910816994417",
            "extra": "mean: 6.0573978255827035 msec\nrounds: 172"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 221.07245403456093,
            "unit": "iter/sec",
            "range": "stddev: 0.00010964043096962037",
            "extra": "mean: 4.523403896550888 msec\nrounds: 232"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 6104.407895033211,
            "unit": "iter/sec",
            "range": "stddev: 0.00002130637243664467",
            "extra": "mean: 163.81605180965047 usec\nrounds: 6466"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 106.69693658474401,
            "unit": "iter/sec",
            "range": "stddev: 0.0067900633940862175",
            "extra": "mean: 9.372340312748815 msec\nrounds: 502"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 624.1825821937043,
            "unit": "iter/sec",
            "range": "stddev: 0.00012650143881951287",
            "extra": "mean: 1.6020953300002003 msec\nrounds: 700"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 137.31838639375334,
            "unit": "iter/sec",
            "range": "stddev: 0.0007520361728647556",
            "extra": "mean: 7.282345986301878 msec\nrounds: 146"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 165.22460130893964,
            "unit": "iter/sec",
            "range": "stddev: 0.00020367662245654092",
            "extra": "mean: 6.052367456648806 msec\nrounds: 173"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2492.909577490582,
            "unit": "iter/sec",
            "range": "stddev: 0.000009241713707868172",
            "extra": "mean: 401.1376942948016 usec\nrounds: 2594"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 672.3600394819806,
            "unit": "iter/sec",
            "range": "stddev: 0.00011924148893739645",
            "extra": "mean: 1.4872983837207956 msec\nrounds: 774"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 143.41427484292595,
            "unit": "iter/sec",
            "range": "stddev: 0.0057157279483255235",
            "extra": "mean: 6.972806584945935 msec\nrounds: 465"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 79.51962691083261,
            "unit": "iter/sec",
            "range": "stddev: 0.0012668146611951648",
            "extra": "mean: 12.57551171764583 msec\nrounds: 85"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 96.74231653497189,
            "unit": "iter/sec",
            "range": "stddev: 0.0006101698840118173",
            "extra": "mean: 10.3367382115406 msec\nrounds: 104"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3343.8827407835156,
            "unit": "iter/sec",
            "range": "stddev: 0.000040140888815042696",
            "extra": "mean: 299.0535486796666 usec\nrounds: 3636"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 15.127747740752872,
            "unit": "iter/sec",
            "range": "stddev: 0.005622673389560943",
            "extra": "mean: 66.10369349999701 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 19.177511253629135,
            "unit": "iter/sec",
            "range": "stddev: 0.0018221693163797395",
            "extra": "mean: 52.14440949999499 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2924.6164984291645,
            "unit": "iter/sec",
            "range": "stddev: 0.000014865040522871182",
            "extra": "mean: 341.92517225321956 usec\nrounds: 3013"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1915.1612944704025,
            "unit": "iter/sec",
            "range": "stddev: 0.000044623955678258124",
            "extra": "mean: 522.1492324888118 usec\nrounds: 2013"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.648114030121696,
            "unit": "iter/sec",
            "range": "stddev: 0.18190040946016753",
            "extra": "mean: 274.11423868421167 msec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 11.11958973919789,
            "unit": "iter/sec",
            "range": "stddev: 0.056249838968909824",
            "extra": "mean: 89.93137547825887 msec\nrounds: 23"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.6084685863444093,
            "unit": "iter/sec",
            "range": "stddev: 0.1936585305196019",
            "extra": "mean: 383.3667023000004 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 8.74015160935228,
            "unit": "iter/sec",
            "range": "stddev: 0.07667278381109255",
            "extra": "mean: 114.41449126923195 msec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.6140080721167906,
            "unit": "iter/sec",
            "range": "stddev: 3.631908632965423",
            "extra": "mean: 1.6286430837179444 sec\nrounds: 39"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 2.417506092736307,
            "unit": "iter/sec",
            "range": "stddev: 0.5904434710345899",
            "extra": "mean: 413.6494228513518 msec\nrounds: 74"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 12.885504030842801,
            "unit": "iter/sec",
            "range": "stddev: 0.05212226698730724",
            "extra": "mean: 77.60658780645255 msec\nrounds: 31"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 47.19147123859779,
            "unit": "iter/sec",
            "range": "stddev: 0.004643023140926473",
            "extra": "mean: 21.190269634613603 msec\nrounds: 104"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.181163059665371,
            "unit": "iter/sec",
            "range": "stddev: 5.59301259955832",
            "extra": "mean: 5.519889109000008 sec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 19.209472058516493,
            "unit": "iter/sec",
            "range": "stddev: 0.01336038687891288",
            "extra": "mean: 52.057651399984806 msec\nrounds: 35"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.1595881649634665,
            "unit": "iter/sec",
            "range": "stddev: 6.938939044500221",
            "extra": "mean: 6.266128821200016 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.548021604206594,
            "unit": "iter/sec",
            "range": "stddev: 0.06497169219768711",
            "extra": "mean: 180.24443150001161 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "3a97a033c7d10a364b6167c07775fd27d7dfc6d8",
          "message": "Fix TOPP-RA planar joint path calculations (#388)",
          "timestamp": "2026-10-31T09:45:26-04:00",
          "tree_id": "30213e5a527178d38181d87683065c7bb922106f",
          "url": "https://github.com/open-planning/roboplan/commit/3a97a033c7d10a364b6167c07775fd27d7dfc6d8"
        },
        "date": 1793455302241,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 95.2557432233613,
            "unit": "iter/sec",
            "range": "stddev: 0.00008240612456124845",
            "extra": "mean: 10.498054670101526 msec\nrounds: 97"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 126.54835349838406,
            "unit": "iter/sec",
            "range": "stddev: 0.0010885429609582488",
            "extra": "mean: 7.902117825758748 msec\nrounds: 132"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3336.803278204498,
            "unit": "iter/sec",
            "range": "stddev: 0.000014497764206826259",
            "extra": "mean: 299.6880297174997 usec\nrounds: 3466"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 67.40493225856727,
            "unit": "iter/sec",
            "range": "stddev: 0.011396753661428212",
            "extra": "mean: 14.835709591161239 msec\nrounds: 362"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 399.3179000708541,
            "unit": "iter/sec",
            "range": "stddev: 0.00010681803636997946",
            "extra": "mean: 2.504270406667375 msec\nrounds: 450"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 77.98972145735065,
            "unit": "iter/sec",
            "range": "stddev: 0.0013993185630294276",
            "extra": "mean: 12.822202481475184 msec\nrounds: 81"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 93.46940384556638,
            "unit": "iter/sec",
            "range": "stddev: 0.00007351654789921538",
            "extra": "mean: 10.698688114586 msec\nrounds: 96"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1325.6493898556766,
            "unit": "iter/sec",
            "range": "stddev: 0.00006637761480953083",
            "extra": "mean: 754.3472713466641 usec\nrounds: 1382"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 428.97942414800474,
            "unit": "iter/sec",
            "range": "stddev: 0.00012363288849834205",
            "extra": "mean: 2.331114136735341 msec\nrounds: 490"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 88.64746681690193,
            "unit": "iter/sec",
            "range": "stddev: 0.009338679623960192",
            "extra": "mean: 11.280638194269704 msec\nrounds: 314"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 46.29143645450337,
            "unit": "iter/sec",
            "range": "stddev: 0.00013230229016131362",
            "extra": "mean: 21.60226764582755 msec\nrounds: 48"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 54.95625777873169,
            "unit": "iter/sec",
            "range": "stddev: 0.00020372768954635533",
            "extra": "mean: 18.196289929824957 msec\nrounds: 57"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1888.9752916209375,
            "unit": "iter/sec",
            "range": "stddev: 0.000016758527306474955",
            "extra": "mean: 529.3875491308813 usec\nrounds: 1954"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 8.735544908383758,
            "unit": "iter/sec",
            "range": "stddev: 0.0008967664005598334",
            "extra": "mean: 114.4748279000055 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 10.649986180675382,
            "unit": "iter/sec",
            "range": "stddev: 0.0013418032851575253",
            "extra": "mean: 93.89683545453988 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1585.9567432943434,
            "unit": "iter/sec",
            "range": "stddev: 0.000020726065462013063",
            "extra": "mean: 630.5342212063134 usec\nrounds: 1641"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1052.1179675717904,
            "unit": "iter/sec",
            "range": "stddev: 0.000027016939119717057",
            "extra": "mean: 950.4637605495183 usec\nrounds: 1090"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 4.219733924184092,
            "unit": "iter/sec",
            "range": "stddev: 0.2690241393982133",
            "extra": "mean: 236.98176661538093 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.396965552520054,
            "unit": "iter/sec",
            "range": "stddev: 0.07295464661685705",
            "extra": "mean: 135.19057144443676 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 0.9026266282790171,
            "unit": "iter/sec",
            "range": "stddev: 1.919976846028453",
            "extra": "mean: 1.10787779650002 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 4.830679267511212,
            "unit": "iter/sec",
            "range": "stddev: 0.13639352132013538",
            "extra": "mean: 207.01022457142025 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.43509577427058366,
            "unit": "iter/sec",
            "range": "stddev: 4.228226102617074",
            "extra": "mean: 2.298344546500021 sec\nrounds: 14"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 1.992949275705953,
            "unit": "iter/sec",
            "range": "stddev: 0.704877144042431",
            "extra": "mean: 501.7689171470633 msec\nrounds: 34"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 9.334774543695826,
            "unit": "iter/sec",
            "range": "stddev: 0.05052747270391101",
            "extra": "mean: 107.126315190477 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 29.251617200812827,
            "unit": "iter/sec",
            "range": "stddev: 0.008260878330821994",
            "extra": "mean: 34.18614407316299 msec\nrounds: 41"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.15331906646197757,
            "unit": "iter/sec",
            "range": "stddev: 6.381997045218498",
            "extra": "mean: 6.522346000899995 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 13.647915870442034,
            "unit": "iter/sec",
            "range": "stddev: 0.017362794420655154",
            "extra": "mean: 73.2712605714217 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.2549510377587933,
            "unit": "iter/sec",
            "range": "stddev: 4.598283006270148",
            "extra": "mean: 3.9223217477000047 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.5926034931773856,
            "unit": "iter/sec",
            "range": "stddev: 0.11360502203761742",
            "extra": "mean: 278.3496708999678 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "ed1f03b988ca80eefcfa927f0a838608853fcdbd",
          "message": "Repo passthrough before 0.8.0 release (#392)",
          "timestamp": "2026-10-31T11:23:19-04:00",
          "tree_id": "f26097d1f20c6d1f19785df8a9fbf40aefd1319c",
          "url": "https://github.com/open-planning/roboplan/commit/ed1f03b988ca80eefcfa927f0a838608853fcdbd"
        },
        "date": 1793461237923,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 90.64802504000622,
            "unit": "iter/sec",
            "range": "stddev: 0.0002631778973703638",
            "extra": "mean: 11.031679946238919 msec\nrounds: 93"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 127.42554426980617,
            "unit": "iter/sec",
            "range": "stddev: 0.00008779319954517017",
            "extra": "mean: 7.847720060607603 msec\nrounds: 132"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3338.7041215011755,
            "unit": "iter/sec",
            "range": "stddev: 0.000014492504781730024",
            "extra": "mean: 299.5174066369115 usec\nrounds: 3465"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 65.29604974081691,
            "unit": "iter/sec",
            "range": "stddev: 0.011665290057614436",
            "extra": "mean: 15.31486213897094 msec\nrounds: 331"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 397.2124508531298,
            "unit": "iter/sec",
            "range": "stddev: 0.00011422324429023173",
            "extra": "mean: 2.5175444471899304 msec\nrounds: 445"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 79.18136865912098,
            "unit": "iter/sec",
            "range": "stddev: 0.00011617416609597576",
            "extra": "mean: 12.62923358025094 msec\nrounds: 81"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 92.88490608647793,
            "unit": "iter/sec",
            "range": "stddev: 0.000124017953966644",
            "extra": "mean: 10.76601185416474 msec\nrounds: 96"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1328.8631461357365,
            "unit": "iter/sec",
            "range": "stddev: 0.000017676095969209235",
            "extra": "mean: 752.5229388052086 usec\nrounds: 1389"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 419.77493723352626,
            "unit": "iter/sec",
            "range": "stddev: 0.00012689018182107968",
            "extra": "mean: 2.382228931032362 msec\nrounds: 493"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 86.23995437482567,
            "unit": "iter/sec",
            "range": "stddev: 0.00925424385376075",
            "extra": "mean: 11.595553444447441 msec\nrounds: 279"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 43.24015147632678,
            "unit": "iter/sec",
            "range": "stddev: 0.0006913124043360278",
            "extra": "mean: 23.12665348888711 msec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 53.223048210018845,
            "unit": "iter/sec",
            "range": "stddev: 0.00031259029170663266",
            "extra": "mean: 18.78885245456042 msec\nrounds: 55"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1882.3762122147648,
            "unit": "iter/sec",
            "range": "stddev: 0.000023616810990117115",
            "extra": "mean: 531.2434323760502 usec\nrounds: 1952"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 8.54213825783401,
            "unit": "iter/sec",
            "range": "stddev: 0.0011482654401472412",
            "extra": "mean: 117.06670739997662 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 10.612808062780475,
            "unit": "iter/sec",
            "range": "stddev: 0.0012522476464928087",
            "extra": "mean: 94.22576890908245 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1568.0808858150542,
            "unit": "iter/sec",
            "range": "stddev: 0.00001916594070063412",
            "extra": "mean: 637.7222049232632 usec\nrounds: 1625"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1046.604349045876,
            "unit": "iter/sec",
            "range": "stddev: 0.000022434969549006542",
            "extra": "mean: 955.4709006432446 usec\nrounds: 1087"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.0377009612170136,
            "unit": "iter/sec",
            "range": "stddev: 0.28431236906511365",
            "extra": "mean: 490.7491428000071 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 6.444022678768682,
            "unit": "iter/sec",
            "range": "stddev: 0.09881359186164497",
            "extra": "mean: 155.18256993333227 msec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.7823398812372722,
            "unit": "iter/sec",
            "range": "stddev: 0.5624382651031613",
            "extra": "mean: 561.0602166999797 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 4.887842156404552,
            "unit": "iter/sec",
            "range": "stddev: 0.1514389924321542",
            "extra": "mean: 204.58925800001484 msec\nrounds: 14"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.831513582385901,
            "unit": "iter/sec",
            "range": "stddev: 3.1962531065852193",
            "extra": "mean: 1.2026261761481432 sec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.9806412892467744,
            "unit": "iter/sec",
            "range": "stddev: 0.49600920385449043",
            "extra": "mean: 251.21580351924206 msec\nrounds: 52"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 8.484017128868524,
            "unit": "iter/sec",
            "range": "stddev: 0.061383395868162646",
            "extra": "mean: 117.86869177777879 msec\nrounds: 36"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 29.361011552766715,
            "unit": "iter/sec",
            "range": "stddev: 0.010989788959748354",
            "extra": "mean: 34.058772062496224 msec\nrounds: 48"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.23749801130090195,
            "unit": "iter/sec",
            "range": "stddev: 4.540836072171919",
            "extra": "mean: 4.2105615728000085 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 12.37492642951476,
            "unit": "iter/sec",
            "range": "stddev: 0.01934158480819283",
            "extra": "mean: 80.80856122222713 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.1053145360157159,
            "unit": "iter/sec",
            "range": "stddev: 8.652734775473292",
            "extra": "mean: 9.495365386700007 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.011777511081889,
            "unit": "iter/sec",
            "range": "stddev: 0.1589642607055626",
            "extra": "mean: 332.0298382999681 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "62b279393556e8151d0ef0871bade34d04a41b24",
          "message": "Cartesian path planning robustness improvements (#393)",
          "timestamp": "2026-10-31T14:12:34-04:00",
          "tree_id": "4f218cf354dbfaa486149687e4d0f67b2af3641b",
          "url": "https://github.com/open-planning/roboplan/commit/62b279393556e8151d0ef0871bade34d04a41b24"
        },
        "date": 1793471267444,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 319.41248263402167,
            "unit": "iter/sec",
            "range": "stddev: 0.00006325900264295869",
            "extra": "mean: 3.1307480276085076 msec\nrounds: 326"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 227.82102694392867,
            "unit": "iter/sec",
            "range": "stddev: 0.00009034181653354059",
            "extra": "mean: 4.389410465813237 msec\nrounds: 234"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 6257.745724288709,
            "unit": "iter/sec",
            "range": "stddev: 0.000005614636143954884",
            "extra": "mean: 159.8019548986493 usec\nrounds: 6430"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 110.36000785509471,
            "unit": "iter/sec",
            "range": "stddev: 0.0068600896559946715",
            "extra": "mean: 9.061253432611418 msec\nrounds: 601"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 645.2766520887158,
            "unit": "iter/sec",
            "range": "stddev: 0.00006773863399221326",
            "extra": "mean: 1.549722892906584 msec\nrounds: 719"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 197.62640138688764,
            "unit": "iter/sec",
            "range": "stddev: 0.00005555871716105365",
            "extra": "mean: 5.060052669998925 msec\nrounds: 200"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 166.9856900767847,
            "unit": "iter/sec",
            "range": "stddev: 0.0001248373518643492",
            "extra": "mean: 5.988537098838662 msec\nrounds: 172"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2552.385912089874,
            "unit": "iter/sec",
            "range": "stddev: 0.000008331422532037547",
            "extra": "mean: 391.79028346117445 usec\nrounds: 2600"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 684.1322491767039,
            "unit": "iter/sec",
            "range": "stddev: 0.0000781806388659673",
            "extra": "mean: 1.461705688049959 msec\nrounds: 795"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 146.46550976774364,
            "unit": "iter/sec",
            "range": "stddev: 0.005574404660309547",
            "extra": "mean: 6.827545963454064 msec\nrounds: 602"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 119.52573452098288,
            "unit": "iter/sec",
            "range": "stddev: 0.0007418072156995864",
            "extra": "mean: 8.3663991190487 msec\nrounds: 126"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 104.74688256257797,
            "unit": "iter/sec",
            "range": "stddev: 0.0001761436331078021",
            "extra": "mean: 9.546823499998478 msec\nrounds: 108"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3501.8953936689472,
            "unit": "iter/sec",
            "range": "stddev: 0.00003640473819002634",
            "extra": "mean: 285.5596434456304 usec\nrounds: 3646"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 22.713297252676252,
            "unit": "iter/sec",
            "range": "stddev: 0.0009585429833936241",
            "extra": "mean: 44.02707316667431 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 18.813651669162944,
            "unit": "iter/sec",
            "range": "stddev: 0.0007964734705079469",
            "extra": "mean: 53.15289224999731 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2978.576751541406,
            "unit": "iter/sec",
            "range": "stddev: 0.000006123471943900805",
            "extra": "mean: 335.7308148875138 usec\nrounds: 3036"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1974.9295600492512,
            "unit": "iter/sec",
            "range": "stddev: 0.000009420539974745523",
            "extra": "mean: 506.3471731999706 usec\nrounds: 2015"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.6095921836908995,
            "unit": "iter/sec",
            "range": "stddev: 0.1303977873471513",
            "extra": "mean: 277.0396070000004 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 12.427912239044016,
            "unit": "iter/sec",
            "range": "stddev: 0.045104803211894196",
            "extra": "mean: 80.46403778571599 msec\nrounds: 98"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.6504506371710645,
            "unit": "iter/sec",
            "range": "stddev: 0.17375661552527655",
            "extra": "mean: 377.29433100000733 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 9.290615694665059,
            "unit": "iter/sec",
            "range": "stddev: 0.06776874807467628",
            "extra": "mean: 107.63549293877574 msec\nrounds: 49"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.5290364172992744,
            "unit": "iter/sec",
            "range": "stddev: 4.831660355276817",
            "extra": "mean: 1.8902290415185214 sec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.3309443928944207,
            "unit": "iter/sec",
            "range": "stddev: 0.4956996353848534",
            "extra": "mean: 300.21515883999825 msec\nrounds: 100"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 15.520080950478963,
            "unit": "iter/sec",
            "range": "stddev: 0.02929367928554724",
            "extra": "mean: 64.43265361764361 msec\nrounds: 34"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 45.69085509566537,
            "unit": "iter/sec",
            "range": "stddev: 0.006137591049167755",
            "extra": "mean: 21.886217666669776 msec\nrounds: 72"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.1865604203157617,
            "unit": "iter/sec",
            "range": "stddev: 5.928551851855619",
            "extra": "mean: 5.360193755499994 sec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 18.776133349214795,
            "unit": "iter/sec",
            "range": "stddev: 0.016653056635604832",
            "extra": "mean: 53.259101935480196 msec\nrounds: 31"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.11296259715760691,
            "unit": "iter/sec",
            "range": "stddev: 5.9757426407163186",
            "extra": "mean: 8.852487683200014 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.814804518820462,
            "unit": "iter/sec",
            "range": "stddev: 0.08573026586867262",
            "extra": "mean: 171.97482679999894 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "2a6b447e648b1a3337f10cbab995cda0c0a71d55",
          "message": "0.8.0 (#394)",
          "timestamp": "2026-10-31T15:44:39-04:00",
          "tree_id": "56319fede36b09817b343eefdf43215ee0173f95",
          "url": "https://github.com/open-planning/roboplan/commit/2a6b447e648b1a3337f10cbab995cda0c0a71d55"
        },
        "date": 1793477136972,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 186.26301456996066,
            "unit": "iter/sec",
            "range": "stddev: 0.00005082073895031997",
            "extra": "mean: 5.368752365083185 msec\nrounds: 189"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 126.97969664740687,
            "unit": "iter/sec",
            "range": "stddev: 0.00010281857154111922",
            "extra": "mean: 7.875274759686723 msec\nrounds: 129"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3304.6484057488465,
            "unit": "iter/sec",
            "range": "stddev: 0.000015853076983368555",
            "extra": "mean: 302.6040526006869 usec\nrounds: 3422"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 65.0019775355352,
            "unit": "iter/sec",
            "range": "stddev: 0.01154601214255482",
            "extra": "mean: 15.384147343106928 msec\nrounds: 341"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 393.4035441018591,
            "unit": "iter/sec",
            "range": "stddev: 0.00012209745458710293",
            "extra": "mean: 2.5419191438221573 msec\nrounds: 445"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 106.27110572187505,
            "unit": "iter/sec",
            "range": "stddev: 0.00026958621165039306",
            "extra": "mean: 9.409895504589242 msec\nrounds: 109"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 92.07923976549411,
            "unit": "iter/sec",
            "range": "stddev: 0.00010424960886643108",
            "extra": "mean: 10.860211297864574 msec\nrounds: 94"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1331.099407121759,
            "unit": "iter/sec",
            "range": "stddev: 0.0000621257051423754",
            "extra": "mean: 751.2586923634078 usec\nrounds: 1401"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 423.99787195047054,
            "unit": "iter/sec",
            "range": "stddev: 0.000131925008606805",
            "extra": "mean: 2.3585024033253057 msec\nrounds: 481"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 87.95801126108377,
            "unit": "iter/sec",
            "range": "stddev: 0.00913148235575725",
            "extra": "mean: 11.36906105154791 msec\nrounds: 291"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 63.14243910380983,
            "unit": "iter/sec",
            "range": "stddev: 0.00013908218741548762",
            "extra": "mean: 15.837208923081704 msec\nrounds: 65"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 53.39833054415146,
            "unit": "iter/sec",
            "range": "stddev: 0.00012123660726445281",
            "extra": "mean: 18.727177232126532 msec\nrounds: 56"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1872.343716933609,
            "unit": "iter/sec",
            "range": "stddev: 0.000020629166134467486",
            "extra": "mean: 534.0899702100256 usec\nrounds: 1947"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 11.974725411328425,
            "unit": "iter/sec",
            "range": "stddev: 0.0007400761912665035",
            "extra": "mean: 83.50922176920832 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 9.915001307741726,
            "unit": "iter/sec",
            "range": "stddev: 0.0006869736447036938",
            "extra": "mean: 100.85727363638273 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1583.030366059544,
            "unit": "iter/sec",
            "range": "stddev: 0.00002139046631848763",
            "extra": "mean: 631.6998217091599 usec\nrounds: 1649"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1032.217805105449,
            "unit": "iter/sec",
            "range": "stddev: 0.00008121701842581033",
            "extra": "mean: 968.7877839869678 usec\nrounds: 1074"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.179149439625072,
            "unit": "iter/sec",
            "range": "stddev: 0.464932324717503",
            "extra": "mean: 458.8946410999938 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 8.092324075108849,
            "unit": "iter/sec",
            "range": "stddev: 0.07260215699226259",
            "extra": "mean: 123.57389431249999 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.4614228985664988,
            "unit": "iter/sec",
            "range": "stddev: 0.2309410819461846",
            "extra": "mean: 406.2690732999954 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 5.401710429622963,
            "unit": "iter/sec",
            "range": "stddev: 0.1566051658723494",
            "extra": "mean: 185.1265470499868 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.422258652503016,
            "unit": "iter/sec",
            "range": "stddev: 5.321933927875191",
            "extra": "mean: 2.368216717578943 sec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.25843278451699,
            "unit": "iter/sec",
            "range": "stddev: 0.46194162511526926",
            "extra": "mean: 234.8281752000048 msec\nrounds: 40"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 8.039443282783878,
            "unit": "iter/sec",
            "range": "stddev: 0.0561718528457821",
            "extra": "mean: 124.38672241664506 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 29.516283995271237,
            "unit": "iter/sec",
            "range": "stddev: 0.009456565424882546",
            "extra": "mean: 33.8796035490175 msec\nrounds: 51"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.14135444846804446,
            "unit": "iter/sec",
            "range": "stddev: 8.129135552244904",
            "extra": "mean: 7.074414783812529 sec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 12.550678069215547,
            "unit": "iter/sec",
            "range": "stddev: 0.025949367575192242",
            "extra": "mean: 79.67696999995657 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.13276915462423344,
            "unit": "iter/sec",
            "range": "stddev: 9.24529632464107",
            "extra": "mean: 7.531869904799987 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.642370787908816,
            "unit": "iter/sec",
            "range": "stddev: 0.15589678675399396",
            "extra": "mean: 274.54645840000467 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "bbad3bb08c9bf8c10b910a4695456b3e5e292b07",
          "message": "Do not copy in Scene::getJointInfo() and Scene::getJointGroupInfo() (#395)",
          "timestamp": "2026-11-03T10:54:48-05:00",
          "tree_id": "328424e9820be34cec7632f260e7dc3bb0d1c024",
          "url": "https://github.com/open-planning/roboplan/commit/bbad3bb08c9bf8c10b910a4695456b3e5e292b07"
        },
        "date": 1793722380512,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 197.21147607298366,
            "unit": "iter/sec",
            "range": "stddev: 0.0000502765007385588",
            "extra": "mean: 5.070698825001045 msec\nrounds: 200"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 134.83479445949314,
            "unit": "iter/sec",
            "range": "stddev: 0.00020868380032370635",
            "extra": "mean: 7.416483289856005 msec\nrounds: 138"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3410.1887876848773,
            "unit": "iter/sec",
            "range": "stddev: 0.000013010343979743119",
            "extra": "mean: 293.2388973922127 usec\nrounds: 3528"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 66.14368899780182,
            "unit": "iter/sec",
            "range": "stddev: 0.011522960472329213",
            "extra": "mean: 15.118600355556724 msec\nrounds: 360"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 401.02176932329485,
            "unit": "iter/sec",
            "range": "stddev: 0.00011471108188871003",
            "extra": "mean: 2.493630212862141 msec\nrounds: 451"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 114.49368128530756,
            "unit": "iter/sec",
            "range": "stddev: 0.00004740107624231935",
            "extra": "mean: 8.734106448268474 msec\nrounds: 116"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 98.13169095098596,
            "unit": "iter/sec",
            "range": "stddev: 0.00009395602103222118",
            "extra": "mean: 10.190387940012897 msec\nrounds: 100"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1446.1250819510876,
            "unit": "iter/sec",
            "range": "stddev: 0.000020904670933485275",
            "extra": "mean: 691.5031157960533 usec\nrounds: 1494"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 431.07584988643225,
            "unit": "iter/sec",
            "range": "stddev: 0.00012011631134999219",
            "extra": "mean: 2.319777366937749 msec\nrounds: 496"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 88.17911198388747,
            "unit": "iter/sec",
            "range": "stddev: 0.009142171919033864",
            "extra": "mean: 11.340554214049298 msec\nrounds: 299"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 89.52312058321158,
            "unit": "iter/sec",
            "range": "stddev: 0.0006961373336175742",
            "extra": "mean: 11.170298728254247 msec\nrounds: 92"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 73.79067663251647,
            "unit": "iter/sec",
            "range": "stddev: 0.00013612500373283364",
            "extra": "mean: 13.551847545457278 msec\nrounds: 77"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1935.6514556914701,
            "unit": "iter/sec",
            "range": "stddev: 0.000022996067679025034",
            "extra": "mean: 516.6219347288281 usec\nrounds: 2007"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 15.493821709794558,
            "unit": "iter/sec",
            "range": "stddev: 0.0007681776193856287",
            "extra": "mean: 64.5418553750261 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 12.468484143951391,
            "unit": "iter/sec",
            "range": "stddev: 0.000654786287198151",
            "extra": "mean: 80.20221130770831 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1630.51043110691,
            "unit": "iter/sec",
            "range": "stddev: 0.000020594502696786415",
            "extra": "mean: 613.3048773696754 usec\nrounds: 1688"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1084.776578180909,
            "unit": "iter/sec",
            "range": "stddev: 0.000020805513740551973",
            "extra": "mean: 921.8488121092428 usec\nrounds: 1123"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.4000461266354893,
            "unit": "iter/sec",
            "range": "stddev: 0.3516291703892323",
            "extra": "mean: 416.6586587241356 msec\nrounds: 58"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.512256443584558,
            "unit": "iter/sec",
            "range": "stddev: 0.07662620305338051",
            "extra": "mean: 133.1157964999979 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.3365312534697344,
            "unit": "iter/sec",
            "range": "stddev: 0.20093623337442806",
            "extra": "mean: 427.9848594000214 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 4.544644073599259,
            "unit": "iter/sec",
            "range": "stddev: 0.13553571717171717",
            "extra": "mean: 220.03923383333776 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.6532097054012991,
            "unit": "iter/sec",
            "range": "stddev: 3.5784231386574032",
            "extra": "mean: 1.5309019320000008 sec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.637866140429093,
            "unit": "iter/sec",
            "range": "stddev: 0.47339125119046777",
            "extra": "mean: 274.88642005998827 msec\nrounds: 50"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 6.966143128873654,
            "unit": "iter/sec",
            "range": "stddev: 0.11059967101819822",
            "extra": "mean: 143.5514575999946 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 28.066910321359806,
            "unit": "iter/sec",
            "range": "stddev: 0.007987315329004948",
            "extra": "mean: 35.62914437500334 msec\nrounds: 48"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.2279404670878586,
            "unit": "iter/sec",
            "range": "stddev: 7.529922346048318",
            "extra": "mean: 4.387110427454528 sec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 12.611825690467189,
            "unit": "iter/sec",
            "range": "stddev: 0.014925607161860878",
            "extra": "mean: 79.29066136363292 msec\nrounds: 22"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.2723310289534832,
            "unit": "iter/sec",
            "range": "stddev: 4.756134916446482",
            "extra": "mean: 3.6720016953000596 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.6535071487116166,
            "unit": "iter/sec",
            "range": "stddev: 0.08957742748870444",
            "extra": "mean: 273.7096054000176 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "ad1042e6d10de07a0049274c838638a80a91b018",
          "message": "Bump to toppra 0.6.11 (#398)",
          "timestamp": "2026-11-05T12:45:11-05:00",
          "tree_id": "9782ce8518ea09c06bd3df9b16d9d30c15d91fd5",
          "url": "https://github.com/open-planning/roboplan/commit/ad1042e6d10de07a0049274c838638a80a91b018"
        },
        "date": 1793901320783,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 202.08557837267665,
            "unit": "iter/sec",
            "range": "stddev: 0.000040151798431085016",
            "extra": "mean: 4.94839863414621 msec\nrounds: 205"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 132.3905742578291,
            "unit": "iter/sec",
            "range": "stddev: 0.0000434086421015994",
            "extra": "mean: 7.553407828358775 msec\nrounds: 134"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 2355.4729716481133,
            "unit": "iter/sec",
            "range": "stddev: 0.00008601986304924522",
            "extra": "mean: 424.5431860338031 usec\nrounds: 3623"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 67.29782960856367,
            "unit": "iter/sec",
            "range": "stddev: 0.011380610944099182",
            "extra": "mean: 14.859320216067555 msec\nrounds: 361"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 399.93247441009515,
            "unit": "iter/sec",
            "range": "stddev: 0.00011276358224131032",
            "extra": "mean: 2.5004221061943297 msec\nrounds: 452"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 113.0822416562047,
            "unit": "iter/sec",
            "range": "stddev: 0.00005373205774260494",
            "extra": "mean: 8.84312147826202 msec\nrounds: 115"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 96.73200333432025,
            "unit": "iter/sec",
            "range": "stddev: 0.00009765497477244098",
            "extra": "mean: 10.337840275506862 msec\nrounds: 98"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1471.6610533154221,
            "unit": "iter/sec",
            "range": "stddev: 0.00003450326486594192",
            "extra": "mean: 679.5042905750319 usec\nrounds: 1528"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 434.97953187298265,
            "unit": "iter/sec",
            "range": "stddev: 0.00011664083975529308",
            "extra": "mean: 2.2989587479992224 msec\nrounds: 500"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 87.91310016046594,
            "unit": "iter/sec",
            "range": "stddev: 0.009353291313140737",
            "extra": "mean: 11.374869026057787 msec\nrounds: 307"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 92.21462734376642,
            "unit": "iter/sec",
            "range": "stddev: 0.00012753990176289558",
            "extra": "mean: 10.844266563829459 msec\nrounds: 94"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 74.61819709453752,
            "unit": "iter/sec",
            "range": "stddev: 0.00009705053477435319",
            "extra": "mean: 13.401556710530675 msec\nrounds: 76"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1984.617782100167,
            "unit": "iter/sec",
            "range": "stddev: 0.00001790804466188442",
            "extra": "mean: 503.87536029319335 usec\nrounds: 2040"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 15.873523825780339,
            "unit": "iter/sec",
            "range": "stddev: 0.0006159224173587374",
            "extra": "mean: 62.9979839999919 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 12.638355172905158,
            "unit": "iter/sec",
            "range": "stddev: 0.0005311920608031298",
            "extra": "mean: 79.12422038461605 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1641.7840507381495,
            "unit": "iter/sec",
            "range": "stddev: 0.000027419916793330013",
            "extra": "mean: 609.0935038322476 usec\nrounds: 1697"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1065.484818786379,
            "unit": "iter/sec",
            "range": "stddev: 0.00005179049147296752",
            "extra": "mean: 938.5398856635346 usec\nrounds: 1102"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 1.805350481657063,
            "unit": "iter/sec",
            "range": "stddev: 0.4675447025986035",
            "extra": "mean: 553.909066500006 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.29276361937093,
            "unit": "iter/sec",
            "range": "stddev: 0.0765127166815792",
            "extra": "mean: 137.12222858064598 msec\nrounds: 62"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.269554544309742,
            "unit": "iter/sec",
            "range": "stddev: 0.2239280974096781",
            "extra": "mean: 440.6150989000082 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 4.553936546207737,
            "unit": "iter/sec",
            "range": "stddev: 0.12556943242137203",
            "extra": "mean: 219.5902358000012 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.5133012459519284,
            "unit": "iter/sec",
            "range": "stddev: 4.032299635010272",
            "extra": "mean: 1.9481737242727284 sec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.335069354967885,
            "unit": "iter/sec",
            "range": "stddev: 0.45455404470182215",
            "extra": "mean: 299.84383938235356 msec\nrounds: 34"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 6.70073486834869,
            "unit": "iter/sec",
            "range": "stddev: 0.10015345628628197",
            "extra": "mean: 149.23736271428348 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 29.554237345842203,
            "unit": "iter/sec",
            "range": "stddev: 0.008330945848052234",
            "extra": "mean: 33.83609559258966 msec\nrounds: 54"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.2026107795787969,
            "unit": "iter/sec",
            "range": "stddev: 7.059300249933245",
            "extra": "mean: 4.935571552899989 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 13.461864405639117,
            "unit": "iter/sec",
            "range": "stddev: 0.015241396877725919",
            "extra": "mean: 74.28391564998265 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.21058428756459718,
            "unit": "iter/sec",
            "range": "stddev: 6.78656198211999",
            "extra": "mean: 4.748692371900006 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.4580084231988852,
            "unit": "iter/sec",
            "range": "stddev: 0.10882869639328058",
            "extra": "mean: 289.18379529999356 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "58592667+laibazahid26@users.noreply.github.com",
            "name": "Laiba Zahid",
            "username": "laibazahid26"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "012352ad58302b9d654fc2644266e2de0b7f0b13",
          "message": "Add Scene::removeGroup (#400)",
          "timestamp": "2026-11-09T17:58:30-05:00",
          "tree_id": "f6d545706bc7e9c35b43453cd6343c518ec8e3f7",
          "url": "https://github.com/open-planning/roboplan/commit/012352ad58302b9d654fc2644266e2de0b7f0b13"
        },
        "date": 1794266292073,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 187.05938384833274,
            "unit": "iter/sec",
            "range": "stddev: 0.00012563357109087074",
            "extra": "mean: 5.345895936505369 msec\nrounds: 189"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 124.7020350426874,
            "unit": "iter/sec",
            "range": "stddev: 0.000102695026481863",
            "extra": "mean: 8.019115322838836 msec\nrounds: 127"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3332.405353424356,
            "unit": "iter/sec",
            "range": "stddev: 0.000016426990007065088",
            "extra": "mean: 300.0835414492439 usec\nrounds: 3450"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 67.7908939732406,
            "unit": "iter/sec",
            "range": "stddev: 0.011361351059381542",
            "extra": "mean: 14.751243734810966 msec\nrounds: 362"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 400.8274277005192,
            "unit": "iter/sec",
            "range": "stddev: 0.00010951949074751953",
            "extra": "mean: 2.4948392522358938 msec\nrounds: 448"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 107.6714579653395,
            "unit": "iter/sec",
            "range": "stddev: 0.0007948922294645262",
            "extra": "mean: 9.28751239090595 msec\nrounds: 110"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 92.96622092248683,
            "unit": "iter/sec",
            "range": "stddev: 0.00007194453004323686",
            "extra": "mean: 10.756595138289828 msec\nrounds: 94"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1334.0025643618346,
            "unit": "iter/sec",
            "range": "stddev: 0.00004389924988275219",
            "extra": "mean: 749.6237463969074 usec\nrounds: 1388"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 430.32896554110346,
            "unit": "iter/sec",
            "range": "stddev: 0.00014269684133042592",
            "extra": "mean: 2.3238036016064636 msec\nrounds: 497"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 89.08814024188446,
            "unit": "iter/sec",
            "range": "stddev: 0.009311008141724364",
            "extra": "mean: 11.224838651754162 msec\nrounds: 313"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 66.3248059881091,
            "unit": "iter/sec",
            "range": "stddev: 0.00013131552923258268",
            "extra": "mean: 15.077315117654214 msec\nrounds: 68"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 56.655190916794204,
            "unit": "iter/sec",
            "range": "stddev: 0.00023901725491749296",
            "extra": "mean: 17.650633310346354 msec\nrounds: 58"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1886.8932128983877,
            "unit": "iter/sec",
            "range": "stddev: 0.000037366986260398994",
            "extra": "mean: 529.9716980082495 usec\nrounds: 1957"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 12.135315994787033,
            "unit": "iter/sec",
            "range": "stddev: 0.0007528024233968133",
            "extra": "mean: 82.40411707693231 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 10.09849488956651,
            "unit": "iter/sec",
            "range": "stddev: 0.0006816707747935292",
            "extra": "mean: 99.02465772727903 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1573.0896852742057,
            "unit": "iter/sec",
            "range": "stddev: 0.00004688130042185195",
            "extra": "mean: 635.6916642204604 usec\nrounds: 1635"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1054.7803864614882,
            "unit": "iter/sec",
            "range": "stddev: 0.000017783332921795616",
            "extra": "mean: 948.0646519743678 usec\nrounds: 1089"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.98605676349783,
            "unit": "iter/sec",
            "range": "stddev: 0.28806683274347383",
            "extra": "mean: 334.8898159687401 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.3499617639908434,
            "unit": "iter/sec",
            "range": "stddev: 0.08278207481401377",
            "extra": "mean: 136.0551295517251 msec\nrounds: 58"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.7162517966393103,
            "unit": "iter/sec",
            "range": "stddev: 0.28145468307748384",
            "extra": "mean: 582.6650856000015 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 4.024112841487352,
            "unit": "iter/sec",
            "range": "stddev: 0.14777017965023792",
            "extra": "mean: 248.50197780000371 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.26028913668139986,
            "unit": "iter/sec",
            "range": "stddev: 5.471588340202126",
            "extra": "mean: 3.841881427514295 sec\nrounds: 35"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.0423008378729106,
            "unit": "iter/sec",
            "range": "stddev: 0.5778574913259267",
            "extra": "mean: 328.69859139215544 msec\nrounds: 51"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 10.181057872756778,
            "unit": "iter/sec",
            "range": "stddev: 0.054336136330328196",
            "extra": "mean: 98.22162023809662 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 31.84770332237471,
            "unit": "iter/sec",
            "range": "stddev: 0.007826289927271407",
            "extra": "mean: 31.399438442314512 msec\nrounds: 52"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.2586426962779043,
            "unit": "iter/sec",
            "range": "stddev: 6.662828751692918",
            "extra": "mean: 3.8663376711999944 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 12.78781230492148,
            "unit": "iter/sec",
            "range": "stddev: 0.019571197802281032",
            "extra": "mean: 78.19945868419909 msec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.2222208393419398,
            "unit": "iter/sec",
            "range": "stddev: 7.514091811601508",
            "extra": "mean: 4.500028003499983 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.711585325249074,
            "unit": "iter/sec",
            "range": "stddev: 0.0766600554772877",
            "extra": "mean: 269.4266499000378 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "3a715cdad8c1f0a398bb61277c72745804157bdb",
          "message": "Singularity threshold in OInK FrameTask and tune example defaults (#401)",
          "timestamp": "2026-11-11T14:55:13-05:00",
          "tree_id": "23149e945903b0c4d3577610adf6652c56fdc6ce",
          "url": "https://github.com/open-planning/roboplan/commit/3a715cdad8c1f0a398bb61277c72745804157bdb"
        },
        "date": 1794427938572,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 308.3210999938762,
            "unit": "iter/sec",
            "range": "stddev: 0.000056795335323218236",
            "extra": "mean: 3.243371926280302 msec\nrounds: 312"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 257.8815372005289,
            "unit": "iter/sec",
            "range": "stddev: 0.0002439530982323548",
            "extra": "mean: 3.877749492482663 msec\nrounds: 266"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 6330.305135358751,
            "unit": "iter/sec",
            "range": "stddev: 0.0000035846927181603364",
            "extra": "mean: 157.97026819676807 usec\nrounds: 6361"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 113.66604309585196,
            "unit": "iter/sec",
            "range": "stddev: 0.006430233137471922",
            "extra": "mean: 8.797702222788937 msec\nrounds: 588"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 642.6780988177006,
            "unit": "iter/sec",
            "range": "stddev: 0.00007278617160545376",
            "extra": "mean: 1.5559889186198266 msec\nrounds: 725"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 192.93978085481845,
            "unit": "iter/sec",
            "range": "stddev: 0.00004986150430368176",
            "extra": "mean: 5.182964319589804 msec\nrounds: 194"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 166.10100705055862,
            "unit": "iter/sec",
            "range": "stddev: 0.000037579957895227616",
            "extra": "mean: 6.020433095240749 msec\nrounds: 168"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2576.2041686768416,
            "unit": "iter/sec",
            "range": "stddev: 0.000008918578487116035",
            "extra": "mean: 388.1679923348652 usec\nrounds: 2609"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 687.3933657744664,
            "unit": "iter/sec",
            "range": "stddev: 0.00007577686822073511",
            "extra": "mean: 1.4547710958387396 msec\nrounds: 793"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 147.34349865766248,
            "unit": "iter/sec",
            "range": "stddev: 0.005327542878835999",
            "extra": "mean: 6.786862054384888 msec\nrounds: 570"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 58.43758815767189,
            "unit": "iter/sec",
            "range": "stddev: 0.00033247739546199694",
            "extra": "mean: 17.112273649998617 msec\nrounds: 60"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 34.73089846087097,
            "unit": "iter/sec",
            "range": "stddev: 0.0007982120369021943",
            "extra": "mean: 28.792805378376105 msec\nrounds: 37"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3542.654839560636,
            "unit": "iter/sec",
            "range": "stddev: 0.000006558963711180958",
            "extra": "mean: 282.27418286225736 usec\nrounds: 3571"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 20.83221851373049,
            "unit": "iter/sec",
            "range": "stddev: 0.0007897175099798404",
            "extra": "mean: 48.00256868181856 msec\nrounds: 22"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 16.81894139087977,
            "unit": "iter/sec",
            "range": "stddev: 0.004622054122714172",
            "extra": "mean: 59.45677416667018 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2887.671135104657,
            "unit": "iter/sec",
            "range": "stddev: 0.00004657907569059229",
            "extra": "mean: 346.2998219718525 usec\nrounds: 3022"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1960.8644736940673,
            "unit": "iter/sec",
            "range": "stddev: 0.00003949186630811073",
            "extra": "mean: 509.97915124450327 usec\nrounds: 2010"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 4.134511331686793,
            "unit": "iter/sec",
            "range": "stddev: 0.1670445569448149",
            "extra": "mean: 241.86655199999686 msec\nrounds: 72"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 11.234924916093513,
            "unit": "iter/sec",
            "range": "stddev: 0.051378168397189936",
            "extra": "mean: 89.00816048779694 msec\nrounds: 41"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.3844652167431817,
            "unit": "iter/sec",
            "range": "stddev: 0.42319027569808015",
            "extra": "mean: 419.381248666671 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 7.653240782795212,
            "unit": "iter/sec",
            "range": "stddev: 0.08431866730701192",
            "extra": "mean: 130.6636009999894 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.3617927739638881,
            "unit": "iter/sec",
            "range": "stddev: 5.207446141340042",
            "extra": "mean: 2.764013191982142 sec\nrounds: 56"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.456487322294426,
            "unit": "iter/sec",
            "range": "stddev: 0.47213204367561895",
            "extra": "mean: 289.3110567916671 msec\nrounds: 72"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 13.268372212635942,
            "unit": "iter/sec",
            "range": "stddev: 0.03248556993771395",
            "extra": "mean: 75.3671953103384 msec\nrounds: 29"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 44.036753238814946,
            "unit": "iter/sec",
            "range": "stddev: 0.005712135030062309",
            "extra": "mean: 22.708304460524545 msec\nrounds: 76"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.1963961741769569,
            "unit": "iter/sec",
            "range": "stddev: 4.0868633452826595",
            "extra": "mean: 5.091748880499983 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 14.83603264553724,
            "unit": "iter/sec",
            "range": "stddev: 0.09711089296886118",
            "extra": "mean: 67.40346451723437 msec\nrounds: 29"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.1545168094489826,
            "unit": "iter/sec",
            "range": "stddev: 6.7930265596898805",
            "extra": "mean: 6.47178778519999 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.557935614787652,
            "unit": "iter/sec",
            "range": "stddev: 0.10189041038770665",
            "extra": "mean: 219.39757041666516 msec\nrounds: 12"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "michela.cavuoto@pal-robotics.com",
            "name": "michelacavuoto-cmd",
            "username": "michelacavuoto-cmd"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "090ed5c4c0476d420dd5a47b2c1643ea5377d1e5",
          "message": "Let add*Geometry exclude collision pairs with allowed_collision_bodies (#403)",
          "timestamp": "2026-11-13T05:40:42-05:00",
          "tree_id": "f5a320d0b678c0beaf033ee41cfcb440f53d1820",
          "url": "https://github.com/open-planning/roboplan/commit/090ed5c4c0476d420dd5a47b2c1643ea5377d1e5"
        },
        "date": 1794567512130,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 225.8609650349587,
            "unit": "iter/sec",
            "range": "stddev: 0.0003559647835732075",
            "extra": "mean: 4.427502556031407 msec\nrounds: 232"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 193.6588358611026,
            "unit": "iter/sec",
            "range": "stddev: 0.00019264618808398088",
            "extra": "mean: 5.16371997979595 msec\nrounds: 198"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4644.883034080417,
            "unit": "iter/sec",
            "range": "stddev: 0.000005884221724833783",
            "extra": "mean: 215.29067420273108 usec\nrounds: 4733"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 81.04452185217048,
            "unit": "iter/sec",
            "range": "stddev: 0.00904804585601367",
            "extra": "mean: 12.338896906863775 msec\nrounds: 408"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 468.4137221165193,
            "unit": "iter/sec",
            "range": "stddev: 0.00011524042477708735",
            "extra": "mean: 2.1348648700587107 msec\nrounds: 531"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 143.6884550326901,
            "unit": "iter/sec",
            "range": "stddev: 0.00007646003179158274",
            "extra": "mean: 6.959501372413625 msec\nrounds: 145"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 123.04572185723357,
            "unit": "iter/sec",
            "range": "stddev: 0.00004081743957501662",
            "extra": "mean: 8.127060290322579 msec\nrounds: 124"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1936.599372335655,
            "unit": "iter/sec",
            "range": "stddev: 0.000009636891534721008",
            "extra": "mean: 516.3690612963176 usec\nrounds: 1974"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 505.0465604346631,
            "unit": "iter/sec",
            "range": "stddev: 0.00011416226743579769",
            "extra": "mean: 1.9800154645927306 msec\nrounds: 579"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 106.68939166134511,
            "unit": "iter/sec",
            "range": "stddev: 0.00749499642825625",
            "extra": "mean: 9.373003111445357 msec\nrounds: 332"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 45.15530823219787,
            "unit": "iter/sec",
            "range": "stddev: 0.0007930840174085454",
            "extra": "mean: 22.145790586962548 msec\nrounds: 46"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 26.542607906702443,
            "unit": "iter/sec",
            "range": "stddev: 0.0011299153904858216",
            "extra": "mean: 37.67527303703581 msec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2684.0072723804115,
            "unit": "iter/sec",
            "range": "stddev: 0.000007686933875029234",
            "extra": "mean: 372.57723192125064 usec\nrounds: 2738"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 15.17167285961051,
            "unit": "iter/sec",
            "range": "stddev: 0.0005835239083992783",
            "extra": "mean: 65.91230968749429 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 12.407110563927235,
            "unit": "iter/sec",
            "range": "stddev: 0.0004398995576949176",
            "extra": "mean: 80.59894323078144 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2256.7265815494047,
            "unit": "iter/sec",
            "range": "stddev: 0.000011495604530093391",
            "extra": "mean: 443.1196974307043 usec\nrounds: 2297"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1488.2707059639288,
            "unit": "iter/sec",
            "range": "stddev: 0.000009901657316102406",
            "extra": "mean: 671.9207708602423 usec\nrounds: 1510"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.2255179080775385,
            "unit": "iter/sec",
            "range": "stddev: 0.22277642270293418",
            "extra": "mean: 310.0277315142908 msec\nrounds: 35"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 6.4098246966926,
            "unit": "iter/sec",
            "range": "stddev: 0.07696644722876066",
            "extra": "mean: 156.01050688889964 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.5014044648155336,
            "unit": "iter/sec",
            "range": "stddev: 0.21833028777249827",
            "extra": "mean: 399.7754118000046 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.901458991255142,
            "unit": "iter/sec",
            "range": "stddev: 0.10535154326100139",
            "extra": "mean: 144.8968980714227 msec\nrounds: 28"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.23130152457573028,
            "unit": "iter/sec",
            "range": "stddev: 5.026902436982554",
            "extra": "mean: 4.323361040677407 sec\nrounds: 31"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.1759540005808065,
            "unit": "iter/sec",
            "range": "stddev: 0.5077503825457633",
            "extra": "mean: 239.46623929787455 msec\nrounds: 47"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 10.411733257077179,
            "unit": "iter/sec",
            "range": "stddev: 0.06079678404810899",
            "extra": "mean: 96.04548784615365 msec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 35.57398948305112,
            "unit": "iter/sec",
            "range": "stddev: 0.008072302558197877",
            "extra": "mean: 28.110426031256353 msec\nrounds: 64"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.42246485450625554,
            "unit": "iter/sec",
            "range": "stddev: 3.478901152005714",
            "extra": "mean: 2.36706080833333 sec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 15.063057401698384,
            "unit": "iter/sec",
            "range": "stddev: 0.015291625339706568",
            "extra": "mean: 66.38758476000021 msec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.1356356106274089,
            "unit": "iter/sec",
            "range": "stddev: 6.603831464378663",
            "extra": "mean: 7.372695086300018 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.6714410204407324,
            "unit": "iter/sec",
            "range": "stddev: 0.09403567594032927",
            "extra": "mean: 272.3726172999932 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "sebastian.jahr@tuta.io",
            "name": "Sebastian Jahr",
            "username": "sjahr"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "3074664cc0e5f0c000cf4f5cd074c277fbdbb440",
          "message": "Add SceneContext::computeDistanceJacobian and use it in OInK (#408)",
          "timestamp": "2026-11-16T22:35:44+01:00",
          "tree_id": "534d889a8c35035ef46370cb2e0f0b62a6c41df6",
          "url": "https://github.com/open-planning/roboplan/commit/3074664cc0e5f0c000cf4f5cd074c277fbdbb440"
        },
        "date": 1794865778192,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 311.9973205433514,
            "unit": "iter/sec",
            "range": "stddev: 0.00003321747895692735",
            "extra": "mean: 3.2051557310122862 msec\nrounds: 316"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 265.9449553026384,
            "unit": "iter/sec",
            "range": "stddev: 0.00003095072309402852",
            "extra": "mean: 3.760176608208365 msec\nrounds: 268"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 6419.043709576217,
            "unit": "iter/sec",
            "range": "stddev: 0.000003152664665759052",
            "extra": "mean: 155.78644502889972 usec\nrounds: 6467"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 119.1206495520478,
            "unit": "iter/sec",
            "range": "stddev: 0.006237437866164504",
            "extra": "mean: 8.394850126829326 msec\nrounds: 615"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 653.7580117107199,
            "unit": "iter/sec",
            "range": "stddev: 0.00006398277762874193",
            "extra": "mean: 1.5296179658024416 msec\nrounds: 731"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 193.14069740973352,
            "unit": "iter/sec",
            "range": "stddev: 0.0002500950226085519",
            "extra": "mean: 5.17757268877711 msec\nrounds: 196"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 167.58303204449322,
            "unit": "iter/sec",
            "range": "stddev: 0.00008878722908129705",
            "extra": "mean: 5.967191235294636 msec\nrounds: 170"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2592.457594299079,
            "unit": "iter/sec",
            "range": "stddev: 0.000011512909284557621",
            "extra": "mean: 385.73437120014654 usec\nrounds: 2632"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 695.5847511643401,
            "unit": "iter/sec",
            "range": "stddev: 0.00007262358959026719",
            "extra": "mean: 1.4376393362938145 msec\nrounds: 788"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 150.4081539729285,
            "unit": "iter/sec",
            "range": "stddev: 0.005228048000973647",
            "extra": "mean: 6.648575716047862 msec\nrounds: 648"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 62.30212511302878,
            "unit": "iter/sec",
            "range": "stddev: 0.00006474284105554476",
            "extra": "mean: 16.050816857142447 msec\nrounds: 63"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 36.20737203584202,
            "unit": "iter/sec",
            "range": "stddev: 0.0008297580244573828",
            "extra": "mean: 27.618684918919016 msec\nrounds: 37"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3609.4990903797966,
            "unit": "iter/sec",
            "range": "stddev: 0.000014281323973926902",
            "extra": "mean: 277.04675218377145 usec\nrounds: 3664"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 21.299653670342433,
            "unit": "iter/sec",
            "range": "stddev: 0.00037209792128830785",
            "extra": "mean: 46.949120181817634 msec\nrounds: 22"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 17.667933848386433,
            "unit": "iter/sec",
            "range": "stddev: 0.0006820009812381441",
            "extra": "mean: 56.59971384210992 msec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 3002.8679848864167,
            "unit": "iter/sec",
            "range": "stddev: 0.000005206585456017368",
            "extra": "mean: 333.0149726971181 usec\nrounds: 3040"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 2003.0931396469905,
            "unit": "iter/sec",
            "range": "stddev: 0.0000064514791858471365",
            "extra": "mean: 499.2279091806147 usec\nrounds: 2026"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.7899137547935204,
            "unit": "iter/sec",
            "range": "stddev: 0.1544055296788587",
            "extra": "mean: 263.85824710000065 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 10.790256282577095,
            "unit": "iter/sec",
            "range": "stddev: 0.05136481218266635",
            "extra": "mean: 92.67620469911255 msec\nrounds: 113"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.9513128419672396,
            "unit": "iter/sec",
            "range": "stddev: 0.2393362050229814",
            "extra": "mean: 338.83225992858 msec\nrounds: 14"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 10.075403366845128,
            "unit": "iter/sec",
            "range": "stddev: 0.07456962516832785",
            "extra": "mean: 99.25160944828019 msec\nrounds: 29"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.57994099626068,
            "unit": "iter/sec",
            "range": "stddev: 3.730263805745277",
            "extra": "mean: 1.724313346439999 sec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.53426623116302,
            "unit": "iter/sec",
            "range": "stddev: 0.4205458513199573",
            "extra": "mean: 220.54285059999756 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 13.22498197296302,
            "unit": "iter/sec",
            "range": "stddev: 0.039379677902241034",
            "extra": "mean: 75.61446979998814 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 44.232537953866796,
            "unit": "iter/sec",
            "range": "stddev: 0.00661017173492629",
            "extra": "mean: 22.607791599997494 msec\nrounds: 85"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.15548120692457526,
            "unit": "iter/sec",
            "range": "stddev: 5.2202986541672844",
            "extra": "mean: 6.431645468800002 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 19.607888973096358,
            "unit": "iter/sec",
            "range": "stddev: 0.01774750372037948",
            "extra": "mean: 50.99988078125506 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.15179106578070672,
            "unit": "iter/sec",
            "range": "stddev: 6.666448615230464",
            "extra": "mean: 6.588003021499992 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.154317758378485,
            "unit": "iter/sec",
            "range": "stddev: 0.06499109721061808",
            "extra": "mean: 194.01209760001166 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "andrew.hoelscher@pal-robotics.com",
            "name": "Andrew Hoelscher",
            "username": "andrewhoelscher"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "0850c06c6b87211c6fde2b7e7344c19df5a7bd86",
          "message": "Add NamedJointState support (#411)",
          "timestamp": "2026-11-18T08:19:44-05:00",
          "tree_id": "d465ec4dd37134b7fe681ed28ffdd60f0baaea80",
          "url": "https://github.com/open-planning/roboplan/commit/0850c06c6b87211c6fde2b7e7344c19df5a7bd86"
        },
        "date": 1795009407926,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 178.2701389182353,
            "unit": "iter/sec",
            "range": "stddev: 0.0003119658110299186",
            "extra": "mean: 5.6094644120889825 msec\nrounds: 182"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 150.99393350008165,
            "unit": "iter/sec",
            "range": "stddev: 0.00012127672272792141",
            "extra": "mean: 6.622782629869427 msec\nrounds: 154"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3381.780448954114,
            "unit": "iter/sec",
            "range": "stddev: 0.000017117819112622076",
            "extra": "mean: 295.7022240486578 usec\nrounds: 3526"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 64.75122117822792,
            "unit": "iter/sec",
            "range": "stddev: 0.01157424477771126",
            "extra": "mean: 15.443724176992696 msec\nrounds: 339"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 393.98774698181126,
            "unit": "iter/sec",
            "range": "stddev: 0.00012265725179708343",
            "extra": "mean: 2.5381499999952175 msec\nrounds: 447"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 104.53268421731974,
            "unit": "iter/sec",
            "range": "stddev: 0.0002252210106615719",
            "extra": "mean: 9.566385934575596 msec\nrounds: 107"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 91.32139960954596,
            "unit": "iter/sec",
            "range": "stddev: 0.00010919647460193072",
            "extra": "mean: 10.95033589361971 msec\nrounds: 94"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1371.6751573631195,
            "unit": "iter/sec",
            "range": "stddev: 0.00003558832092908735",
            "extra": "mean: 729.0355844326725 usec\nrounds: 1439"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 383.0394583122401,
            "unit": "iter/sec",
            "range": "stddev: 0.0001255562380771451",
            "extra": "mean: 2.6106970921644206 msec\nrounds: 434"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 85.71031142030938,
            "unit": "iter/sec",
            "range": "stddev: 0.009378274012996119",
            "extra": "mean: 11.667207637318727 msec\nrounds: 284"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 31.946940445718962,
            "unit": "iter/sec",
            "range": "stddev: 0.0004325467209012661",
            "extra": "mean: 31.30190203030865 msec\nrounds: 33"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 19.349207909173398,
            "unit": "iter/sec",
            "range": "stddev: 0.00035217193164178415",
            "extra": "mean: 51.681702149983266 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1944.1680862886358,
            "unit": "iter/sec",
            "range": "stddev: 0.0000169297123482703",
            "extra": "mean: 514.3588185880434 usec\nrounds: 2012"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 10.994496104855148,
            "unit": "iter/sec",
            "range": "stddev: 0.0019229423249584674",
            "extra": "mean: 90.95460041669412 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 9.387565875917625,
            "unit": "iter/sec",
            "range": "stddev: 0.0010963610767596044",
            "extra": "mean: 106.52388629999905 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1607.9733935193726,
            "unit": "iter/sec",
            "range": "stddev: 0.000023390692337216208",
            "extra": "mean: 621.9008374331985 usec\nrounds: 1667"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1066.3735572738726,
            "unit": "iter/sec",
            "range": "stddev: 0.000033699527108306524",
            "extra": "mean: 937.7576864869444 usec\nrounds: 1110"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 1.7924296981563066,
            "unit": "iter/sec",
            "range": "stddev: 0.2257020219068852",
            "extra": "mean: 557.9019367000001 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 8.075772235298906,
            "unit": "iter/sec",
            "range": "stddev: 0.08689391327571379",
            "extra": "mean: 123.82716734246621 msec\nrounds: 73"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.7598660296494373,
            "unit": "iter/sec",
            "range": "stddev: 0.3721567516876085",
            "extra": "mean: 568.2250711999927 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.603632084021576,
            "unit": "iter/sec",
            "range": "stddev: 0.08080211468798595",
            "extra": "mean: 151.43181620000328 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.48051339612718397,
            "unit": "iter/sec",
            "range": "stddev: 4.2177493649762745",
            "extra": "mean: 2.081107432300007 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.5504749242701585,
            "unit": "iter/sec",
            "range": "stddev: 0.39903430364218795",
            "extra": "mean: 219.7572817435947 msec\nrounds: 39"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 8.397420534103507,
            "unit": "iter/sec",
            "range": "stddev: 0.07236256815136526",
            "extra": "mean: 119.08418733333785 msec\nrounds: 24"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 28.560602242089562,
            "unit": "iter/sec",
            "range": "stddev: 0.009147283864808476",
            "extra": "mean: 35.01326728069854 msec\nrounds: 57"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.25196836195858896,
            "unit": "iter/sec",
            "range": "stddev: 3.912414623684144",
            "extra": "mean: 3.9687522363000083 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 10.150273233204182,
            "unit": "iter/sec",
            "range": "stddev: 0.05458333375427646",
            "extra": "mean: 98.5195153888804 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.1658217538461589,
            "unit": "iter/sec",
            "range": "stddev: 6.604775386771384",
            "extra": "mean: 6.030571844799988 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.017656410863289,
            "unit": "iter/sec",
            "range": "stddev: 0.15854094719825532",
            "extra": "mean: 331.3829886000576 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "andrew.hoelscher@pal-robotics.com",
            "name": "Andrew Hoelscher",
            "username": "andrewhoelscher"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "27ef3a490cb207700a37dcbfb1a02edb8fb61221",
          "message": "Add `clone` function for Scenes (#414)",
          "timestamp": "2026-11-18T20:07:22-05:00",
          "tree_id": "29a6183fa30366672f6fb527bef8eacca56dc243",
          "url": "https://github.com/open-planning/roboplan/commit/27ef3a490cb207700a37dcbfb1a02edb8fb61221"
        },
        "date": 1795051385994,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 280.0020584573253,
            "unit": "iter/sec",
            "range": "stddev: 0.00004131338103110306",
            "extra": "mean: 3.5714023157883625 msec\nrounds: 285"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 234.2849105938298,
            "unit": "iter/sec",
            "range": "stddev: 0.00008183905271401543",
            "extra": "mean: 4.26830732489494 msec\nrounds: 237"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5737.666153617987,
            "unit": "iter/sec",
            "range": "stddev: 0.000010773636154309577",
            "extra": "mean: 174.28689178254686 usec\nrounds: 5914"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 101.19431073701402,
            "unit": "iter/sec",
            "range": "stddev: 0.007093976487718837",
            "extra": "mean: 9.881978470102155 msec\nrounds: 485"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 562.9162328274665,
            "unit": "iter/sec",
            "range": "stddev: 0.00007309396005088071",
            "extra": "mean: 1.7764632492069194 msec\nrounds: 630"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 171.2748034411256,
            "unit": "iter/sec",
            "range": "stddev: 0.00016285235575544567",
            "extra": "mean: 5.838570413795525 msec\nrounds: 174"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 146.08605991383163,
            "unit": "iter/sec",
            "range": "stddev: 0.000043783813604107416",
            "extra": "mean: 6.845280108107828 msec\nrounds: 148"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2278.7171599030708,
            "unit": "iter/sec",
            "range": "stddev: 0.000015224946130846842",
            "extra": "mean: 438.84340610422083 usec\nrounds: 2359"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 593.7517828011581,
            "unit": "iter/sec",
            "range": "stddev: 0.0000873106712479366",
            "extra": "mean: 1.6842054692994335 msec\nrounds: 684"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 131.87827417689365,
            "unit": "iter/sec",
            "range": "stddev: 0.005942648355445113",
            "extra": "mean: 7.582750125002846 msec\nrounds: 480"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 53.46296108083911,
            "unit": "iter/sec",
            "range": "stddev: 0.0003339985490245992",
            "extra": "mean: 18.70453824074469 msec\nrounds: 54"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 31.297852399062073,
            "unit": "iter/sec",
            "range": "stddev: 0.0005064557488498134",
            "extra": "mean: 31.951074062511964 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3266.6264662272433,
            "unit": "iter/sec",
            "range": "stddev: 0.000009156113218039604",
            "extra": "mean: 306.1262162474731 usec\nrounds: 3385"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 17.30773794020955,
            "unit": "iter/sec",
            "range": "stddev: 0.0006702214615652831",
            "extra": "mean: 57.77762544444284 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.331479654847492,
            "unit": "iter/sec",
            "range": "stddev: 0.0005550068031550704",
            "extra": "mean: 69.77646580000965 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2744.263427055595,
            "unit": "iter/sec",
            "range": "stddev: 0.000012714349979793197",
            "extra": "mean: 364.39650441026754 usec\nrounds: 2835"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1702.1337703434858,
            "unit": "iter/sec",
            "range": "stddev: 0.000019583764145423257",
            "extra": "mean: 587.4978908374533 usec\nrounds: 1768"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.441008522364183,
            "unit": "iter/sec",
            "range": "stddev: 0.2171071576237306",
            "extra": "mean: 290.6124740757512 msec\nrounds: 66"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 10.03505193465666,
            "unit": "iter/sec",
            "range": "stddev: 0.05385469744686605",
            "extra": "mean: 99.65070499998504 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 0.8905149895239272,
            "unit": "iter/sec",
            "range": "stddev: 2.2174027975113133",
            "extra": "mean: 1.1229457243999945 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 7.998308679331417,
            "unit": "iter/sec",
            "range": "stddev: 0.06942462479918567",
            "extra": "mean: 125.02643247367024 msec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.3709755663502665,
            "unit": "iter/sec",
            "range": "stddev: 5.636232028542408",
            "extra": "mean: 2.6955953186842048 sec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 2.8076615200519224,
            "unit": "iter/sec",
            "range": "stddev: 0.4780427504259794",
            "extra": "mean: 356.168289111113 msec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 10.808155528593634,
            "unit": "iter/sec",
            "range": "stddev: 0.060620228292968946",
            "extra": "mean: 92.52272484000059 msec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 42.459392738321604,
            "unit": "iter/sec",
            "range": "stddev: 0.005929491845285303",
            "extra": "mean: 23.55191479451973 msec\nrounds: 73"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.16496487361177126,
            "unit": "iter/sec",
            "range": "stddev: 7.512181969016738",
            "extra": "mean: 6.061896560799982 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 17.435507847968807,
            "unit": "iter/sec",
            "range": "stddev: 0.010624555972863168",
            "extra": "mean: 57.354222699999966 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.2017648892877179,
            "unit": "iter/sec",
            "range": "stddev: 6.625966345517379",
            "extra": "mean: 4.956263716299986 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.269923953218045,
            "unit": "iter/sec",
            "range": "stddev: 0.17288747349403694",
            "extra": "mean: 234.1962083999988 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "andrew.hoelscher@pal-robotics.com",
            "name": "Andrew Hoelscher",
            "username": "andrewhoelscher"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "ed49f2736ad2cffad05d66facb0c9887c5e535d1",
          "message": "Disallow object names that shadow model frames (#417)",
          "timestamp": "2026-11-19T07:39:51-05:00",
          "tree_id": "e0bd7a7e1240b6f0c23eaae9205992299e77ad2a",
          "url": "https://github.com/open-planning/roboplan/commit/ed49f2736ad2cffad05d66facb0c9887c5e535d1"
        },
        "date": 1795092947705,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 231.19441508272428,
            "unit": "iter/sec",
            "range": "stddev: 0.00006653277706031042",
            "extra": "mean: 4.325364000000551 msec\nrounds: 234"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 191.4324474883594,
            "unit": "iter/sec",
            "range": "stddev: 0.0002807367556034289",
            "extra": "mean: 5.223774825638207 msec\nrounds: 195"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4730.523832660706,
            "unit": "iter/sec",
            "range": "stddev: 0.000007333554011557513",
            "extra": "mean: 211.39307936591564 usec\nrounds: 4788"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 81.11618626369362,
            "unit": "iter/sec",
            "range": "stddev: 0.008962212305291239",
            "extra": "mean: 12.327995755978792 msec\nrounds: 418"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 470.3286797201219,
            "unit": "iter/sec",
            "range": "stddev: 0.00009133118383523868",
            "extra": "mean: 2.1261727024494217 msec\nrounds: 531"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 142.47756016265996,
            "unit": "iter/sec",
            "range": "stddev: 0.00006797060528876723",
            "extra": "mean: 7.018649104170136 msec\nrounds: 144"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 119.53745081386352,
            "unit": "iter/sec",
            "range": "stddev: 0.00035664360450276075",
            "extra": "mean: 8.365579098362566 msec\nrounds: 122"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1937.96141892252,
            "unit": "iter/sec",
            "range": "stddev: 0.000010815289832898423",
            "extra": "mean: 516.0061445165335 usec\nrounds: 1979"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 479.54743785229306,
            "unit": "iter/sec",
            "range": "stddev: 0.00012955126835269826",
            "extra": "mean: 2.085299432478697 msec\nrounds: 585"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 107.76373448051248,
            "unit": "iter/sec",
            "range": "stddev: 0.007182012335167765",
            "extra": "mean: 9.27955962941165 msec\nrounds: 340"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 43.825506319625525,
            "unit": "iter/sec",
            "range": "stddev: 0.0005614177133172574",
            "extra": "mean: 22.81776262222416 msec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 26.498279794974845,
            "unit": "iter/sec",
            "range": "stddev: 0.0001287747977935766",
            "extra": "mean: 37.73829877778107 msec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2715.465018294386,
            "unit": "iter/sec",
            "range": "stddev: 0.0000209348163507684",
            "extra": "mean: 368.26105041416116 usec\nrounds: 2777"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 15.22922090999997,
            "unit": "iter/sec",
            "range": "stddev: 0.0004972477694828272",
            "extra": "mean: 65.6632408124942 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 12.571228872898718,
            "unit": "iter/sec",
            "range": "stddev: 0.0004804788902184227",
            "extra": "mean: 79.54671815384874 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2262.4395921384917,
            "unit": "iter/sec",
            "range": "stddev: 0.00001003991445439595",
            "extra": "mean: 442.00075152273354 usec\nrounds: 2298"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1485.2367506237697,
            "unit": "iter/sec",
            "range": "stddev: 0.000014351742051697221",
            "extra": "mean: 673.2933315715626 usec\nrounds: 1514"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 2.9098800368127713,
            "unit": "iter/sec",
            "range": "stddev: 0.2793345741817959",
            "extra": "mean: 343.6567787499971 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 10.270574322943832,
            "unit": "iter/sec",
            "range": "stddev: 0.06167046146622692",
            "extra": "mean: 97.36553853332832 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.598834374236857,
            "unit": "iter/sec",
            "range": "stddev: 0.22594982421633367",
            "extra": "mean: 384.7878918000106 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 7.017998419100207,
            "unit": "iter/sec",
            "range": "stddev: 0.059072961438927665",
            "extra": "mean: 142.49077020000414 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.270588988732286,
            "unit": "iter/sec",
            "range": "stddev: 6.384884956128268",
            "extra": "mean: 3.695641883599983 sec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.862385080460535,
            "unit": "iter/sec",
            "range": "stddev: 0.48091141552774824",
            "extra": "mean: 258.9073795512808 msec\nrounds: 78"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 12.261887350090653,
            "unit": "iter/sec",
            "range": "stddev: 0.034298615531431285",
            "extra": "mean: 81.55351386363918 msec\nrounds: 22"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 34.29124630988918,
            "unit": "iter/sec",
            "range": "stddev: 0.008305514074042312",
            "extra": "mean: 29.16196136363851 msec\nrounds: 55"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.21830499549971905,
            "unit": "iter/sec",
            "range": "stddev: 6.169967444233189",
            "extra": "mean: 4.580747214285744 sec\nrounds: 14"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 15.255257275127981,
            "unit": "iter/sec",
            "range": "stddev: 0.015557589036605543",
            "extra": "mean: 65.55117242305641 msec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.16401889807544096,
            "unit": "iter/sec",
            "range": "stddev: 5.967844909268647",
            "extra": "mean: 6.096858421399998 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.418686241279426,
            "unit": "iter/sec",
            "range": "stddev: 0.061158489215054804",
            "extra": "mean: 226.3116105999984 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "36a83513027fb5fd2bb46f789e585d478b98ba69",
          "message": "Remove hpp-fcl backwards compatibility includes/imports (#418)",
          "timestamp": "2026-11-23T11:03:25-05:00",
          "tree_id": "45ea95d5b45ac977b9cdc7bee9d61cf77e52bc1a",
          "url": "https://github.com/open-planning/roboplan/commit/36a83513027fb5fd2bb46f789e585d478b98ba69"
        },
        "date": 1795450940262,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 276.4750473442401,
            "unit": "iter/sec",
            "range": "stddev: 0.00004877560710942551",
            "extra": "mean: 3.6169629397147594 msec\nrounds: 282"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 232.88388667446725,
            "unit": "iter/sec",
            "range": "stddev: 0.000051420521535244955",
            "extra": "mean: 4.2939853601714955 msec\nrounds: 236"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5653.393312238223,
            "unit": "iter/sec",
            "range": "stddev: 0.00001629045437304243",
            "extra": "mean: 176.88491579654345 usec\nrounds: 5938"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 100.80024266692851,
            "unit": "iter/sec",
            "range": "stddev: 0.007122510798600952",
            "extra": "mean: 9.920611037656652 msec\nrounds: 478"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 554.7208013187188,
            "unit": "iter/sec",
            "range": "stddev: 0.00007473983647155653",
            "extra": "mean: 1.8027086736656244 msec\nrounds: 619"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 170.47999457214604,
            "unit": "iter/sec",
            "range": "stddev: 0.00003245518043106431",
            "extra": "mean: 5.865790895346412 msec\nrounds: 172"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 145.6036083957848,
            "unit": "iter/sec",
            "range": "stddev: 0.00007353706166747441",
            "extra": "mean: 6.8679616598633 msec\nrounds: 147"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2285.3266823970202,
            "unit": "iter/sec",
            "range": "stddev: 0.000010478260573885864",
            "extra": "mean: 437.57420228040473 usec\nrounds: 2368"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 589.3536987751935,
            "unit": "iter/sec",
            "range": "stddev: 0.00008382158422565109",
            "extra": "mean: 1.6967739442006047 msec\nrounds: 681"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 131.23652259930958,
            "unit": "iter/sec",
            "range": "stddev: 0.0059422900025766804",
            "extra": "mean: 7.619830060974664 msec\nrounds: 492"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 52.951137825525294,
            "unit": "iter/sec",
            "range": "stddev: 0.00008202919639687341",
            "extra": "mean: 18.885335444443392 msec\nrounds: 54"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 31.38763009888433,
            "unit": "iter/sec",
            "range": "stddev: 0.00011586071384870366",
            "extra": "mean: 31.859684749997896 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3262.8503866529963,
            "unit": "iter/sec",
            "range": "stddev: 0.000008243098724851406",
            "extra": "mean: 306.4804945058456 usec\nrounds: 3367"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 17.162377156626512,
            "unit": "iter/sec",
            "range": "stddev: 0.0005310821136360517",
            "extra": "mean: 58.26698661111133 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.354200568994505,
            "unit": "iter/sec",
            "range": "stddev: 0.0007719782801218251",
            "extra": "mean: 69.66601833333925 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2735.5303639148437,
            "unit": "iter/sec",
            "range": "stddev: 0.000013904095833042768",
            "extra": "mean: 365.5598245924386 usec\nrounds: 2822"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1724.225277822361,
            "unit": "iter/sec",
            "range": "stddev: 0.000019765008136575413",
            "extra": "mean: 579.9706180290817 usec\nrounds: 1775"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.2416753018480153,
            "unit": "iter/sec",
            "range": "stddev: 0.22220242020833025",
            "extra": "mean: 308.482468750007 msec\nrounds: 76"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 9.710817890045563,
            "unit": "iter/sec",
            "range": "stddev: 0.05644015820914484",
            "extra": "mean: 102.97793773118609 msec\nrounds: 93"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.8682963150517633,
            "unit": "iter/sec",
            "range": "stddev: 0.14024870525776828",
            "extra": "mean: 348.6390143000108 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 8.949970312758444,
            "unit": "iter/sec",
            "range": "stddev: 0.11304026353395902",
            "extra": "mean: 111.73221419231648 msec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.33752728421884914,
            "unit": "iter/sec",
            "range": "stddev: 5.48964891439738",
            "extra": "mean: 2.962723450088884 sec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.7306230736923367,
            "unit": "iter/sec",
            "range": "stddev: 0.48408065210393864",
            "extra": "mean: 268.0517383414623 msec\nrounds: 82"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 11.279008282003877,
            "unit": "iter/sec",
            "range": "stddev: 0.03876228240956427",
            "extra": "mean: 88.66027712698298 msec\nrounds: 63"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 41.24212745191209,
            "unit": "iter/sec",
            "range": "stddev: 0.006696360734966892",
            "extra": "mean: 24.247051783785647 msec\nrounds: 74"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.18785567267625386,
            "unit": "iter/sec",
            "range": "stddev: 9.409428076300687",
            "extra": "mean: 5.323235576299988 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 18.65062607091056,
            "unit": "iter/sec",
            "range": "stddev: 0.011168074377079453",
            "extra": "mean: 53.617503037053716 msec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.10553270343606032,
            "unit": "iter/sec",
            "range": "stddev: 9.797375067063976",
            "extra": "mean: 9.475735648200043 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.273640395794493,
            "unit": "iter/sec",
            "range": "stddev: 0.0579872195495393",
            "extra": "mean: 189.6223339000244 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "73f1510e8aa5b7b7c38cf5b30802a76d01c58ad5",
          "message": "TOPP-RA: Validate non-positive velocity/acceleration limits and prevent edge case segfault with adaptive algorithm (#419)",
          "timestamp": "2026-11-24T12:27:01-05:00",
          "tree_id": "3353b448941295b79ad5807acd697633a78e8750",
          "url": "https://github.com/open-planning/roboplan/commit/73f1510e8aa5b7b7c38cf5b30802a76d01c58ad5"
        },
        "date": 1795542252464,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 232.13364485929822,
            "unit": "iter/sec",
            "range": "stddev: 0.00004842632732322533",
            "extra": "mean: 4.307863259572407 msec\nrounds: 235"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 190.73770848036554,
            "unit": "iter/sec",
            "range": "stddev: 0.000286965620885445",
            "extra": "mean: 5.242801792928846 msec\nrounds: 198"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4726.156737039444,
            "unit": "iter/sec",
            "range": "stddev: 0.000006084102069691798",
            "extra": "mean: 211.58841224263318 usec\nrounds: 4803"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 84.54674124834152,
            "unit": "iter/sec",
            "range": "stddev: 0.008729650981330894",
            "extra": "mean: 11.827776981524005 msec\nrounds: 433"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 471.4214461164463,
            "unit": "iter/sec",
            "range": "stddev: 0.00009195625794573148",
            "extra": "mean: 2.1212441823297725 msec\nrounds: 532"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 141.43557682109102,
            "unit": "iter/sec",
            "range": "stddev: 0.00040879166587707693",
            "extra": "mean: 7.070356854166547 msec\nrounds: 144"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 120.4574076845566,
            "unit": "iter/sec",
            "range": "stddev: 0.00011849839414207427",
            "extra": "mean: 8.301689528457338 msec\nrounds: 123"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1928.64477519977,
            "unit": "iter/sec",
            "range": "stddev: 0.000007340055539895464",
            "extra": "mean: 518.4987991873306 usec\nrounds: 1967"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 509.42333405901076,
            "unit": "iter/sec",
            "range": "stddev: 0.00010302132812061509",
            "extra": "mean: 1.9630039166681785 msec\nrounds: 588"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 113.23961746031162,
            "unit": "iter/sec",
            "range": "stddev: 0.006827915538402974",
            "extra": "mean: 8.830831668523443 msec\nrounds: 359"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 44.363613677427196,
            "unit": "iter/sec",
            "range": "stddev: 0.0001069666406162371",
            "extra": "mean: 22.54099513333409 msec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 26.418459977582877,
            "unit": "iter/sec",
            "range": "stddev: 0.00023441829697497135",
            "extra": "mean: 37.852319962955455 msec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2732.049608466903,
            "unit": "iter/sec",
            "range": "stddev: 0.00000836120737699161",
            "extra": "mean: 366.02556443371196 usec\nrounds: 2778"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 14.999466820514549,
            "unit": "iter/sec",
            "range": "stddev: 0.0009135321763037354",
            "extra": "mean: 66.66903643750288 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 12.597690938411334,
            "unit": "iter/sec",
            "range": "stddev: 0.000495291106494965",
            "extra": "mean: 79.37962638461963 msec\nrounds: 13"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2273.5455984439764,
            "unit": "iter/sec",
            "range": "stddev: 0.000008030516472034674",
            "extra": "mean: 439.84162916477413 usec\nrounds: 2311"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1493.2013878121338,
            "unit": "iter/sec",
            "range": "stddev: 0.00000999819401142131",
            "extra": "mean: 669.7020295870595 usec\nrounds: 1521"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.557476938755482,
            "unit": "iter/sec",
            "range": "stddev: 0.21246120339939192",
            "extra": "mean: 281.0980976730749 msec\nrounds: 52"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 9.021169445026246,
            "unit": "iter/sec",
            "range": "stddev: 0.06766331289261512",
            "extra": "mean: 110.85037323529518 msec\nrounds: 68"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 0.6447687980490497,
            "unit": "iter/sec",
            "range": "stddev: 3.090697775879073",
            "extra": "mean: 1.550943536699998 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.284519304119868,
            "unit": "iter/sec",
            "range": "stddev: 0.07321317040122864",
            "extra": "mean: 159.1211597272749 msec\nrounds: 11"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.2665993317913018,
            "unit": "iter/sec",
            "range": "stddev: 5.961928675886984",
            "extra": "mean: 3.7509471358420954 sec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 4.810960049764754,
            "unit": "iter/sec",
            "range": "stddev: 0.43019908752600095",
            "extra": "mean: 207.85872043333598 msec\nrounds: 60"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 8.60206606267534,
            "unit": "iter/sec",
            "range": "stddev: 0.07929678164110537",
            "extra": "mean: 116.2511416110874 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 34.660076725889006,
            "unit": "iter/sec",
            "range": "stddev: 0.008743827636757746",
            "extra": "mean: 28.85163838235418 msec\nrounds: 68"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.14670894967077167,
            "unit": "iter/sec",
            "range": "stddev: 8.468676052216452",
            "extra": "mean: 6.816216749176459 sec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 15.473296224059748,
            "unit": "iter/sec",
            "range": "stddev: 0.01863769003888163",
            "extra": "mean: 64.62747080645167 msec\nrounds: 31"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.15276315164719853,
            "unit": "iter/sec",
            "range": "stddev: 6.685630348276419",
            "extra": "mean: 6.54608123239999 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 3.784822083846079,
            "unit": "iter/sec",
            "range": "stddev: 0.10141971048157636",
            "extra": "mean: 264.21321210000315 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "3937c33975228d12cece0bdd0c27ea093c2c82ed",
          "message": "Bump ProxSuite to 0.8.4 (#405)",
          "timestamp": "2026-12-11T20:13:15-05:00",
          "tree_id": "55caa90531ae3635f8cccd727e37153be62e6d69",
          "url": "https://github.com/open-planning/roboplan/commit/3937c33975228d12cece0bdd0c27ea093c2c82ed"
        },
        "date": 1797039035470,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 276.5717424520887,
            "unit": "iter/sec",
            "range": "stddev: 0.000041469018076812866",
            "extra": "mean: 3.615698375886079 msec\nrounds: 282"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 232.10275361205362,
            "unit": "iter/sec",
            "range": "stddev: 0.000035194737798364106",
            "extra": "mean: 4.308436605932916 msec\nrounds: 236"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5444.691110479231,
            "unit": "iter/sec",
            "range": "stddev: 0.000006997224455781647",
            "extra": "mean: 183.66514825337487 usec\nrounds: 5639"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 102.14141615391495,
            "unit": "iter/sec",
            "range": "stddev: 0.007091234075870669",
            "extra": "mean: 9.790347908365781 msec\nrounds: 502"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 556.5734497327201,
            "unit": "iter/sec",
            "range": "stddev: 0.00007402836032964579",
            "extra": "mean: 1.796708054400051 msec\nrounds: 625"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 170.1572331323317,
            "unit": "iter/sec",
            "range": "stddev: 0.00012829829724909778",
            "extra": "mean: 5.8769173757209465 msec\nrounds: 173"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 145.1153169972084,
            "unit": "iter/sec",
            "range": "stddev: 0.00005116261028495093",
            "extra": "mean: 6.891071326531555 msec\nrounds: 147"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2210.9773141148116,
            "unit": "iter/sec",
            "range": "stddev: 0.00000885416065498011",
            "extra": "mean: 452.28867506510835 usec\nrounds: 2302"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 585.8931741375627,
            "unit": "iter/sec",
            "range": "stddev: 0.00008595320896328084",
            "extra": "mean: 1.7067957848664208 msec\nrounds: 674"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 132.917280649271,
            "unit": "iter/sec",
            "range": "stddev: 0.005968003367819656",
            "extra": "mean: 7.5234762185565724 msec\nrounds: 485"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 52.5226768540183,
            "unit": "iter/sec",
            "range": "stddev: 0.00008453288793253925",
            "extra": "mean: 19.039395169812142 msec\nrounds: 53"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 30.73454701024724,
            "unit": "iter/sec",
            "range": "stddev: 0.0003459443569524095",
            "extra": "mean: 32.536676062496994 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3158.3912551191834,
            "unit": "iter/sec",
            "range": "stddev: 0.000008760936324517507",
            "extra": "mean: 316.61688474446606 usec\nrounds: 3271"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 17.055150107577443,
            "unit": "iter/sec",
            "range": "stddev: 0.0005400094721686163",
            "extra": "mean: 58.633315666668295 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.177747216478686,
            "unit": "iter/sec",
            "range": "stddev: 0.0006363302787518805",
            "extra": "mean: 70.53306739999623 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2651.6995765094443,
            "unit": "iter/sec",
            "range": "stddev: 0.000008961046025157985",
            "extra": "mean: 377.11662695830216 usec\nrounds: 2745"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1670.261860894242,
            "unit": "iter/sec",
            "range": "stddev: 0.00001839507167547506",
            "extra": "mean: 598.708515959653 usec\nrounds: 1723"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 3.2923061580829094,
            "unit": "iter/sec",
            "range": "stddev: 0.20231031404747865",
            "extra": "mean: 303.73845929999845 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 9.360371014618817,
            "unit": "iter/sec",
            "range": "stddev: 0.07147301420360376",
            "extra": "mean: 106.8333721428587 msec\nrounds: 28"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 1.5250028326584497,
            "unit": "iter/sec",
            "range": "stddev: 0.5266175580918803",
            "extra": "mean: 655.7364868999997 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 8.687013389427351,
            "unit": "iter/sec",
            "range": "stddev: 0.052318613681842104",
            "extra": "mean: 115.11436153846196 msec\nrounds: 26"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.29296307126562315,
            "unit": "iter/sec",
            "range": "stddev: 5.338382070399225",
            "extra": "mean: 3.4133994966666705 sec\nrounds: 36"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.831706212565207,
            "unit": "iter/sec",
            "range": "stddev: 0.47408753769806466",
            "extra": "mean: 260.98034257447193 msec\nrounds: 47"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 11.700921296195181,
            "unit": "iter/sec",
            "range": "stddev: 0.056986736324292256",
            "extra": "mean: 85.46335580645027 msec\nrounds: 31"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 41.86572976720244,
            "unit": "iter/sec",
            "range": "stddev: 0.0065085093965931715",
            "extra": "mean: 23.88588484090868 msec\nrounds: 88"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.23971203633170957,
            "unit": "iter/sec",
            "range": "stddev: 4.472450470976425",
            "extra": "mean: 4.171672041600016 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 16.52630560217185,
            "unit": "iter/sec",
            "range": "stddev: 0.014922450377479498",
            "extra": "mean: 60.509591439999895 msec\nrounds: 25"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.120722550733921,
            "unit": "iter/sec",
            "range": "stddev: 9.662814165619766",
            "extra": "mean: 8.283456520099993 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.358490184432319,
            "unit": "iter/sec",
            "range": "stddev: 0.05995085500719023",
            "extra": "mean: 186.61973160000116 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "7ac985abae2cbb16473ca55130a261f716ebfbc3",
          "message": "Drop ROS 2 Kilted (#422)",
          "timestamp": "2026-12-14T09:56:54-05:00",
          "tree_id": "3d08d35b8416d7b1658544900a338fe3c725f067",
          "url": "https://github.com/open-planning/roboplan/commit/7ac985abae2cbb16473ca55130a261f716ebfbc3"
        },
        "date": 1797261093560,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 275.8975978319225,
            "unit": "iter/sec",
            "range": "stddev: 0.000032499426652572086",
            "extra": "mean: 3.6245331886115317 msec\nrounds: 281"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 232.18036725730224,
            "unit": "iter/sec",
            "range": "stddev: 0.00003575967799945999",
            "extra": "mean: 4.306996374468649 msec\nrounds: 235"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5641.932456250416,
            "unit": "iter/sec",
            "range": "stddev: 0.00001062409063471796",
            "extra": "mean: 177.24423462250948 usec\nrounds: 5869"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 100.46276409927317,
            "unit": "iter/sec",
            "range": "stddev: 0.007148096790210563",
            "extra": "mean: 9.953936754237034 msec\nrounds: 472"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 556.7385976693996,
            "unit": "iter/sec",
            "range": "stddev: 0.000072773730900671",
            "extra": "mean: 1.7961750886074115 msec\nrounds: 632"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 168.02334529330167,
            "unit": "iter/sec",
            "range": "stddev: 0.00032549940996519865",
            "extra": "mean: 5.951553923976452 msec\nrounds: 171"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 141.5487080122836,
            "unit": "iter/sec",
            "range": "stddev: 0.0005540548770234312",
            "extra": "mean: 7.064705952054468 msec\nrounds: 146"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2289.017951626945,
            "unit": "iter/sec",
            "range": "stddev: 0.00001008859715605318",
            "extra": "mean: 436.86857033569305 usec\nrounds: 2353"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 594.2997046402188,
            "unit": "iter/sec",
            "range": "stddev: 0.00008807265532139073",
            "extra": "mean: 1.6826526955879724 msec\nrounds: 680"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 131.00442509878064,
            "unit": "iter/sec",
            "range": "stddev: 0.006013573460003959",
            "extra": "mean: 7.633329937106894 msec\nrounds: 477"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 53.11693002904827,
            "unit": "iter/sec",
            "range": "stddev: 0.00021921844967347288",
            "extra": "mean: 18.82638924073974 msec\nrounds: 54"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 31.237140120885627,
            "unit": "iter/sec",
            "range": "stddev: 0.00018254211167615598",
            "extra": "mean: 32.013173937500916 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3254.0653376669343,
            "unit": "iter/sec",
            "range": "stddev: 0.000010770375322205913",
            "extra": "mean: 307.30790449246774 usec\nrounds: 3361"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 17.197324147572004,
            "unit": "iter/sec",
            "range": "stddev: 0.0005161323210970099",
            "extra": "mean: 58.148581222223726 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.269771919852431,
            "unit": "iter/sec",
            "range": "stddev: 0.0006031999081074143",
            "extra": "mean: 70.07820486666485 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2714.340466269824,
            "unit": "iter/sec",
            "range": "stddev: 0.000011791061754006186",
            "extra": "mean: 368.4136210717323 usec\nrounds: 2800"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1704.7423914743883,
            "unit": "iter/sec",
            "range": "stddev: 0.000011264576714429851",
            "extra": "mean: 586.5988931824036 usec\nrounds: 1760"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 4.618643255434098,
            "unit": "iter/sec",
            "range": "stddev: 0.16471717137032071",
            "extra": "mean: 216.51379954999612 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 9.110484703611114,
            "unit": "iter/sec",
            "range": "stddev: 0.05671410862443957",
            "extra": "mean: 109.76364403571536 msec\nrounds: 84"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.57200265557527,
            "unit": "iter/sec",
            "range": "stddev: 0.20863975715616628",
            "extra": "mean: 388.80208689999733 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 7.167980724939522,
            "unit": "iter/sec",
            "range": "stddev: 0.09830391948753402",
            "extra": "mean: 139.5093037179501 msec\nrounds: 39"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.3751978816221115,
            "unit": "iter/sec",
            "range": "stddev: 5.755550488257285",
            "extra": "mean: 2.6652602506086938 sec\nrounds: 46"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.9941183571661734,
            "unit": "iter/sec",
            "range": "stddev: 0.42278927012563366",
            "extra": "mean: 250.36814399999403 msec\nrounds: 66"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 11.420332640831239,
            "unit": "iter/sec",
            "range": "stddev: 0.04458603698624786",
            "extra": "mean: 87.56312372414524 msec\nrounds: 29"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 42.54009857998101,
            "unit": "iter/sec",
            "range": "stddev: 0.005006920774548509",
            "extra": "mean: 23.507232784613034 msec\nrounds: 65"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.16292909469699357,
            "unit": "iter/sec",
            "range": "stddev: 6.441544389588258",
            "extra": "mean: 6.1376392096190315 sec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 15.621635677351799,
            "unit": "iter/sec",
            "range": "stddev: 0.01356597759472558",
            "extra": "mean: 64.01378323332665 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.15166396097194743,
            "unit": "iter/sec",
            "range": "stddev: 6.79812816357519",
            "extra": "mean: 6.593524220199981 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.110276759971802,
            "unit": "iter/sec",
            "range": "stddev: 0.09898930230740051",
            "extra": "mean: 195.68411790000937 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "fb91f2afc64dac19dd142446214ed15fbb7e5d12",
          "message": "0.9.0 (#423)",
          "timestamp": "2026-12-14T11:52:36-05:00",
          "tree_id": "beb48d33ac6a1dcb95d64620723ce7e201e23937",
          "url": "https://github.com/open-planning/roboplan/commit/fb91f2afc64dac19dd142446214ed15fbb7e5d12"
        },
        "date": 1797268163071,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 277.36629051831216,
            "unit": "iter/sec",
            "range": "stddev: 0.000022016515320991534",
            "extra": "mean: 3.6053407864788043 msec\nrounds: 281"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 231.56730987933605,
            "unit": "iter/sec",
            "range": "stddev: 0.00003487500093904221",
            "extra": "mean: 4.318398829787655 msec\nrounds: 235"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5536.320719979713,
            "unit": "iter/sec",
            "range": "stddev: 0.000016029033625294066",
            "extra": "mean: 180.62537388615453 usec\nrounds: 5836"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 100.4081056262576,
            "unit": "iter/sec",
            "range": "stddev: 0.007148073646381059",
            "extra": "mean: 9.959355310638301 msec\nrounds: 470"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 561.26598179993,
            "unit": "iter/sec",
            "range": "stddev: 0.00007278683126616562",
            "extra": "mean: 1.781686459587465 msec\nrounds: 631"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 169.57348114942903,
            "unit": "iter/sec",
            "range": "stddev: 0.00005663778306126763",
            "extra": "mean: 5.897148499999211 msec\nrounds: 172"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 144.6589603727188,
            "unit": "iter/sec",
            "range": "stddev: 0.00004214402111069263",
            "extra": "mean: 6.91281063698692 msec\nrounds: 146"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2281.0160181226247,
            "unit": "iter/sec",
            "range": "stddev: 0.000010888144145939415",
            "extra": "mean: 438.401130046883 usec\nrounds: 2353"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 594.7189985858348,
            "unit": "iter/sec",
            "range": "stddev: 0.00008523495555466699",
            "extra": "mean: 1.681466377193046 msec\nrounds: 684"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 133.703132660342,
            "unit": "iter/sec",
            "range": "stddev: 0.005975864074108174",
            "extra": "mean: 7.479256320346579 msec\nrounds: 462"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 51.745272255612214,
            "unit": "iter/sec",
            "range": "stddev: 0.00006816173050347539",
            "extra": "mean: 19.325437018867778 msec\nrounds: 53"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 30.887818549178807,
            "unit": "iter/sec",
            "range": "stddev: 0.00011338194147044798",
            "extra": "mean: 32.37522256250713 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3246.178532725258,
            "unit": "iter/sec",
            "range": "stddev: 0.00000778203112725476",
            "extra": "mean: 308.05452932389153 usec\nrounds: 3342"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 17.231857141241555,
            "unit": "iter/sec",
            "range": "stddev: 0.0005005616926368606",
            "extra": "mean: 58.03205027777696 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.316665525819584,
            "unit": "iter/sec",
            "range": "stddev: 0.0005493902608766443",
            "extra": "mean: 69.84866679999868 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2718.7851681067173,
            "unit": "iter/sec",
            "range": "stddev: 0.000008393584548935705",
            "extra": "mean: 367.8113341689189 usec\nrounds: 2792"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1715.9311456785051,
            "unit": "iter/sec",
            "range": "stddev: 0.00001252523334287578",
            "extra": "mean: 582.7739664953659 usec\nrounds: 1761"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 4.532185147856077,
            "unit": "iter/sec",
            "range": "stddev: 0.12724003343155896",
            "extra": "mean: 220.6441191999943 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 7.753076576645332,
            "unit": "iter/sec",
            "range": "stddev: 0.05364378268902221",
            "extra": "mean: 128.98105547058697 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.7158360822912404,
            "unit": "iter/sec",
            "range": "stddev: 0.1910898538203564",
            "extra": "mean: 368.21073500000807 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 6.534208986899551,
            "unit": "iter/sec",
            "range": "stddev: 0.19366428099740865",
            "extra": "mean: 153.04071265625296 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.3250683639264906,
            "unit": "iter/sec",
            "range": "stddev: 5.3383974131762",
            "extra": "mean: 3.0762759805999926 sec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.3025433794221803,
            "unit": "iter/sec",
            "range": "stddev: 0.5176930057167597",
            "extra": "mean: 302.7969310655844 msec\nrounds: 61"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 13.285171451931253,
            "unit": "iter/sec",
            "range": "stddev: 0.041162837479014926",
            "extra": "mean: 75.27189269767617 msec\nrounds: 43"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 43.859610564590554,
            "unit": "iter/sec",
            "range": "stddev: 0.005966444139943227",
            "extra": "mean: 22.80002004412087 msec\nrounds: 68"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.12536812548351567,
            "unit": "iter/sec",
            "range": "stddev: 7.6591590374180045",
            "extra": "mean: 7.976509149699996 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 16.99204698631301,
            "unit": "iter/sec",
            "range": "stddev: 0.014747459210024103",
            "extra": "mean: 58.851061370386624 msec\nrounds: 27"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.1588737882480676,
            "unit": "iter/sec",
            "range": "stddev: 6.635700141245057",
            "extra": "mean: 6.294304498100007 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 6.606730731402096,
            "unit": "iter/sec",
            "range": "stddev: 0.06791023582838128",
            "extra": "mean: 151.36079260003044 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "53b6182e81b894b5dcefada5442b855b67572679",
          "message": "Speed up collision checking even more (#424)",
          "timestamp": "2026-12-15T06:02:45-05:00",
          "tree_id": "047f5d51d25b9fa5ad5bd8fdc0121876d09ed965",
          "url": "https://github.com/open-planning/roboplan/commit/53b6182e81b894b5dcefada5442b855b67572679"
        },
        "date": 1797333529100,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 283.7796220859297,
            "unit": "iter/sec",
            "range": "stddev: 0.00030288386509677085",
            "extra": "mean: 3.5238612013416364 msec\nrounds: 298"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 258.6011658752594,
            "unit": "iter/sec",
            "range": "stddev: 0.00012538467685950167",
            "extra": "mean: 3.8669585909073847 msec\nrounds: 264"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 6015.671529361756,
            "unit": "iter/sec",
            "range": "stddev: 0.000005349101473425097",
            "extra": "mean: 166.23248046691418 usec\nrounds: 6169"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 107.30815859191108,
            "unit": "iter/sec",
            "range": "stddev: 0.006805953110944396",
            "extra": "mean: 9.318955922102463 msec\nrounds: 552"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 581.9784904391439,
            "unit": "iter/sec",
            "range": "stddev: 0.0002522873727161632",
            "extra": "mean: 1.7182765624987777 msec\nrounds: 672"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 180.23869653594141,
            "unit": "iter/sec",
            "range": "stddev: 0.0002747825067317153",
            "extra": "mean: 5.548198135135703 msec\nrounds: 185"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 162.86297600313569,
            "unit": "iter/sec",
            "range": "stddev: 0.00038427323548553973",
            "extra": "mean: 6.140130952665058 msec\nrounds: 169"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2413.990235035493,
            "unit": "iter/sec",
            "range": "stddev: 0.00001378130407695678",
            "extra": "mean: 414.25188283137237 usec\nrounds: 2458"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 651.0347866707194,
            "unit": "iter/sec",
            "range": "stddev: 0.00007792626966363696",
            "extra": "mean: 1.536016232118454 msec\nrounds: 741"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 142.78747005623973,
            "unit": "iter/sec",
            "range": "stddev: 0.005491193161448041",
            "extra": "mean: 7.003415633081319 msec\nrounds: 526"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 54.02257359863262,
            "unit": "iter/sec",
            "range": "stddev: 0.0006207244641156854",
            "extra": "mean: 18.510780464285606 msec\nrounds: 56"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 33.05509479508394,
            "unit": "iter/sec",
            "range": "stddev: 0.0001460372272448284",
            "extra": "mean: 30.252522529408186 msec\nrounds: 34"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3319.2138642452082,
            "unit": "iter/sec",
            "range": "stddev: 0.000007275579981928674",
            "extra": "mean: 301.2761578191952 usec\nrounds: 3447"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 19.583370049299106,
            "unit": "iter/sec",
            "range": "stddev: 0.00045205116804091275",
            "extra": "mean: 51.063734049992604 msec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 16.431902401645228,
            "unit": "iter/sec",
            "range": "stddev: 0.0006175137396601009",
            "extra": "mean: 60.85722611764515 msec\nrounds: 17"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2745.31487130823,
            "unit": "iter/sec",
            "range": "stddev: 0.00001398032476326561",
            "extra": "mean: 364.2569420546898 usec\nrounds: 2813"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1860.4937963167083,
            "unit": "iter/sec",
            "range": "stddev: 0.000008586232737640184",
            "extra": "mean: 537.4917142856046 usec\nrounds: 1890"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 9.70560111358811,
            "unit": "iter/sec",
            "range": "stddev: 0.07526765176594587",
            "extra": "mean: 103.03328854098203 msec\nrounds: 61"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 23.984795155556224,
            "unit": "iter/sec",
            "range": "stddev: 0.02314498315941148",
            "extra": "mean: 41.69308070026789 msec\nrounds: 377"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 2.004288668259879,
            "unit": "iter/sec",
            "range": "stddev: 0.4196456413422223",
            "extra": "mean: 498.9301271000045 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 8.45232847866124,
            "unit": "iter/sec",
            "range": "stddev: 0.11862914112886265",
            "extra": "mean: 118.31059364583396 msec\nrounds: 48"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.28117573042445115,
            "unit": "iter/sec",
            "range": "stddev: 6.211339321039756",
            "extra": "mean: 3.5564947177000006 sec\nrounds: 40"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.1766783178370113,
            "unit": "iter/sec",
            "range": "stddev: 0.5056470252527161",
            "extra": "mean: 314.7942284193561 msec\nrounds: 93"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 25.911082679542066,
            "unit": "iter/sec",
            "range": "stddev: 0.02263504791836052",
            "extra": "mean: 38.5935243373502 msec\nrounds: 83"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 86.12755377544232,
            "unit": "iter/sec",
            "range": "stddev: 0.004455373714727414",
            "extra": "mean: 11.610686199300039 msec\nrounds: 286"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.33110402176417164,
            "unit": "iter/sec",
            "range": "stddev: 4.660404329310693",
            "extra": "mean: 3.0201988930000025 sec\nrounds: 20"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 46.708618027509154,
            "unit": "iter/sec",
            "range": "stddev: 0.014079049500993495",
            "extra": "mean: 21.409325350003883 msec\nrounds: 100"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.22674211307348383,
            "unit": "iter/sec",
            "range": "stddev: 6.833914389059924",
            "extra": "mean: 4.41029673070002 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.820524257901794,
            "unit": "iter/sec",
            "range": "stddev: 0.09823519902402741",
            "extra": "mean: 171.80582980002632 msec\nrounds: 15"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "81fab875fb1bf4b4f65c20c34fd2ae846f8a1deb",
          "message": "Add Unitree G1 model (#433)",
          "timestamp": "2026-12-19T19:39:51-05:00",
          "tree_id": "49c22a132589503ebc7ab166c4eaa728a6a77a9a",
          "url": "https://github.com/open-planning/roboplan/commit/81fab875fb1bf4b4f65c20c34fd2ae846f8a1deb"
        },
        "date": 1797728437326,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 273.9072971609001,
            "unit": "iter/sec",
            "range": "stddev: 0.00011102567227649878",
            "extra": "mean: 3.650870241009222 msec\nrounds: 278"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 245.63844354945238,
            "unit": "iter/sec",
            "range": "stddev: 0.00007336301637723721",
            "extra": "mean: 4.071024004020275 msec\nrounds: 249"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5671.018818467609,
            "unit": "iter/sec",
            "range": "stddev: 0.000007289210819869816",
            "extra": "mean: 176.3351581101285 usec\nrounds: 5863"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 100.18061957759876,
            "unit": "iter/sec",
            "range": "stddev: 0.0072016977798749285",
            "extra": "mean: 9.981970606853867 msec\nrounds: 496"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 557.8379720225212,
            "unit": "iter/sec",
            "range": "stddev: 0.00007592386194327054",
            "extra": "mean: 1.7926352277066355 msec\nrounds: 628"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 169.33051459732962,
            "unit": "iter/sec",
            "range": "stddev: 0.00023359553827663658",
            "extra": "mean: 5.9056101162747545 msec\nrounds: 172"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 154.3753206261785,
            "unit": "iter/sec",
            "range": "stddev: 0.00004468731984791375",
            "extra": "mean: 6.477719339748034 msec\nrounds: 156"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2258.3564133473583,
            "unit": "iter/sec",
            "range": "stddev: 0.000013103851309796537",
            "extra": "mean: 442.7999026592043 usec\nrounds: 2332"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 593.3254597938044,
            "unit": "iter/sec",
            "range": "stddev: 0.00008438452667562391",
            "extra": "mean: 1.685415623909895 msec\nrounds: 686"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 131.33287335956322,
            "unit": "iter/sec",
            "range": "stddev: 0.005966525027050048",
            "extra": "mean: 7.61423986561384 msec\nrounds: 506"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 50.962569247368336,
            "unit": "iter/sec",
            "range": "stddev: 0.00008211686416605088",
            "extra": "mean: 19.622244615377966 msec\nrounds: 52"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 30.90015356111497,
            "unit": "iter/sec",
            "range": "stddev: 0.00038751773264109323",
            "extra": "mean: 32.362298718748406 msec\nrounds: 32"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3223.5203905463636,
            "unit": "iter/sec",
            "range": "stddev: 0.00001161650397817702",
            "extra": "mean: 310.2198462689132 usec\nrounds: 3324"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 17.29248577789449,
            "unit": "iter/sec",
            "range": "stddev: 0.0005220441311461637",
            "extra": "mean: 57.82858594444128 msec\nrounds: 18"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 14.778369327218819,
            "unit": "iter/sec",
            "range": "stddev: 0.0009001351476434752",
            "extra": "mean: 67.66646426667648 msec\nrounds: 15"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2701.990207733751,
            "unit": "iter/sec",
            "range": "stddev: 0.00001267132808598623",
            "extra": "mean: 370.0975662819789 usec\nrounds: 2776"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1707.1304959656998,
            "unit": "iter/sec",
            "range": "stddev: 0.00001757795302610169",
            "extra": "mean: 585.7783001142593 usec\nrounds: 1756"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 9.01115898585079,
            "unit": "iter/sec",
            "range": "stddev: 0.08313245065636042",
            "extra": "mean: 110.97351645556222 msec\nrounds: 90"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 26.193932912352913,
            "unit": "iter/sec",
            "range": "stddev: 0.02230975200994608",
            "extra": "mean: 38.176779460575226 msec\nrounds: 241"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 3.9566064654209527,
            "unit": "iter/sec",
            "range": "stddev: 0.12871432424319706",
            "extra": "mean: 252.74184044826598 msec\nrounds: 29"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 11.526343636735263,
            "unit": "iter/sec",
            "range": "stddev: 0.0765794369003632",
            "extra": "mean: 86.7577812631692 msec\nrounds: 38"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.38271278237399586,
            "unit": "iter/sec",
            "range": "stddev: 5.233713244829854",
            "extra": "mean: 2.6129255307254846 sec\nrounds: 51"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 5.9047430274297374,
            "unit": "iter/sec",
            "range": "stddev: 0.36529856231036373",
            "extra": "mean: 169.35538013333118 msec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 27.497540577019333,
            "unit": "iter/sec",
            "range": "stddev: 0.02270367133117524",
            "extra": "mean: 36.366888784073126 msec\nrounds: 88"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 77.27142398208565,
            "unit": "iter/sec",
            "range": "stddev: 0.00427114110791391",
            "extra": "mean: 12.941394741629669 msec\nrounds: 209"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.27513430049598236,
            "unit": "iter/sec",
            "range": "stddev: 5.160213619436317",
            "extra": "mean: 3.634588628888903 sec\nrounds: 45"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 43.43992927258422,
            "unit": "iter/sec",
            "range": "stddev: 0.010339795001233191",
            "extra": "mean: 23.02029530768871 msec\nrounds: 78"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.2584298635356866,
            "unit": "iter/sec",
            "range": "stddev: 4.8108105292552334",
            "extra": "mean: 3.869521835900014 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 6.630381901708587,
            "unit": "iter/sec",
            "range": "stddev: 0.0898705964628587",
            "extra": "mean: 150.82087500002217 msec\nrounds: 12"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "f1bdb3727d4c54f46a09020cfe97e83027c1575e",
          "message": "Decimate robot model meshes (#431)",
          "timestamp": "2026-12-19T21:15:24-05:00",
          "tree_id": "29e7d8de932912ea1b781f4223b85899b0cc7248",
          "url": "https://github.com/open-planning/roboplan/commit/f1bdb3727d4c54f46a09020cfe97e83027c1575e"
        },
        "date": 1797733530782,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 177.74189106802467,
            "unit": "iter/sec",
            "range": "stddev: 0.00014483391385118288",
            "extra": "mean: 5.6261357071827485 msec\nrounds: 181"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 159.68008469588747,
            "unit": "iter/sec",
            "range": "stddev: 0.000054399186369868335",
            "extra": "mean: 6.262521728395318 msec\nrounds: 162"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 3322.194567210093,
            "unit": "iter/sec",
            "range": "stddev: 0.00003768328523993331",
            "extra": "mean: 301.0058501298972 usec\nrounds: 3463"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 211.99073742700645,
            "unit": "iter/sec",
            "range": "stddev: 0.0015583060921495217",
            "extra": "mean: 4.717187232505025 msec\nrounds: 443"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 410.08601105133846,
            "unit": "iter/sec",
            "range": "stddev: 0.00011199388740277841",
            "extra": "mean: 2.4385128315796427 msec\nrounds: 475"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 105.12339083966431,
            "unit": "iter/sec",
            "range": "stddev: 0.0003419564284011478",
            "extra": "mean: 9.512630747663136 msec\nrounds: 107"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 96.1283223850148,
            "unit": "iter/sec",
            "range": "stddev: 0.00044844588814070503",
            "extra": "mean: 10.402761383838397 msec\nrounds: 99"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1349.413992253866,
            "unit": "iter/sec",
            "range": "stddev: 0.000019960600307488935",
            "extra": "mean: 741.0624209770825 usec\nrounds: 1392"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 434.129605321254,
            "unit": "iter/sec",
            "range": "stddev: 0.0001326414450481282",
            "extra": "mean: 2.303459583826365 msec\nrounds: 507"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 258.3822731634587,
            "unit": "iter/sec",
            "range": "stddev: 0.0013615680050047903",
            "extra": "mean: 3.870234547272431 msec\nrounds: 550"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 32.78530462748012,
            "unit": "iter/sec",
            "range": "stddev: 0.0008201744540687507",
            "extra": "mean: 30.501470441174913 msec\nrounds: 34"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 19.773336231777165,
            "unit": "iter/sec",
            "range": "stddev: 0.0012218920269681456",
            "extra": "mean: 50.573155095240246 msec\nrounds: 21"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 1904.9422632629248,
            "unit": "iter/sec",
            "range": "stddev: 0.000016905932418256566",
            "extra": "mean: 524.950293394786 usec\nrounds: 1953"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 11.292550836186455,
            "unit": "iter/sec",
            "range": "stddev: 0.0005949156302082304",
            "extra": "mean: 88.55395158333461 msec\nrounds: 12"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 9.813012054376937,
            "unit": "iter/sec",
            "range": "stddev: 0.0016407124846279165",
            "extra": "mean: 101.90551019999674 msec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 1575.863463735024,
            "unit": "iter/sec",
            "range": "stddev: 0.00007531588628820501",
            "extra": "mean: 634.5727425076889 usec\nrounds: 1635"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1054.9476339598268,
            "unit": "iter/sec",
            "range": "stddev: 0.00003388311024515629",
            "extra": "mean: 947.9143493089069 usec\nrounds: 1085"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 11.225092025923395,
            "unit": "iter/sec",
            "range": "stddev: 0.07065752822824095",
            "extra": "mean: 89.0861293333351 msec\nrounds: 63"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 26.825202923681868,
            "unit": "iter/sec",
            "range": "stddev: 0.020905208204029652",
            "extra": "mean: 37.278375967742576 msec\nrounds: 124"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 9.6611634959026,
            "unit": "iter/sec",
            "range": "stddev: 0.062265041032795086",
            "extra": "mean: 103.5072018421084 msec\nrounds: 19"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 26.771745045446924,
            "unit": "iter/sec",
            "range": "stddev: 0.02416756020396144",
            "extra": "mean: 37.352813509258716 msec\nrounds: 108"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.3304326090685003,
            "unit": "iter/sec",
            "range": "stddev: 5.194530578696208",
            "extra": "mean: 3.026335696162164 sec\nrounds: 37"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.8932968011782303,
            "unit": "iter/sec",
            "range": "stddev: 0.47408044507759095",
            "extra": "mean: 256.8517251747592 msec\nrounds: 103"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 18.39017750053493,
            "unit": "iter/sec",
            "range": "stddev: 0.03533049937567713",
            "extra": "mean: 54.376854164181516 msec\nrounds: 67"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 63.625617500929735,
            "unit": "iter/sec",
            "range": "stddev: 0.005036601549653019",
            "extra": "mean: 15.716939800000958 msec\nrounds: 155"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.18850227959190355,
            "unit": "iter/sec",
            "range": "stddev: 6.980521886032588",
            "extra": "mean: 5.304975632999993 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 31.906316847642756,
            "unit": "iter/sec",
            "range": "stddev: 0.018862967482146137",
            "extra": "mean: 31.341756078432482 msec\nrounds: 51"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.29327355528054766,
            "unit": "iter/sec",
            "range": "stddev: 6.639323396466111",
            "extra": "mean: 3.409785785299982 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 6.228758749202052,
            "unit": "iter/sec",
            "range": "stddev: 0.04045762776028468",
            "extra": "mean: 160.54563039997447 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "dennis.hvel@gmail.com",
            "name": "Denis Hadjivelichkov",
            "username": "dennisushi"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "3de63e881912d67f6b26b9c3fa92a188b3d9e172",
          "message": "Resolve Cartesian path samples with fast_return (#436)",
          "timestamp": "2026-12-21T04:17:55-05:00",
          "tree_id": "5415e050a4088347e276d96332411494569812d5",
          "url": "https://github.com/open-planning/roboplan/commit/3de63e881912d67f6b26b9c3fa92a188b3d9e172"
        },
        "date": 1797845284826,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 1307.815658810439,
            "unit": "iter/sec",
            "range": "stddev: 0.000017410202645164877",
            "extra": "mean: 764.6337564956046 usec\nrounds: 1347"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 832.2306879073353,
            "unit": "iter/sec",
            "range": "stddev: 0.00001682547334520384",
            "extra": "mean: 1.2015899131459868 msec\nrounds: 852"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5645.640961026992,
            "unit": "iter/sec",
            "range": "stddev: 0.000012374988972629564",
            "extra": "mean: 177.12780655078907 usec\nrounds: 5862"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 308.2877665776062,
            "unit": "iter/sec",
            "range": "stddev: 0.0010131491432440241",
            "extra": "mean: 3.2437226137815856 msec\nrounds: 624"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 576.8061990953274,
            "unit": "iter/sec",
            "range": "stddev: 0.00006940332123547207",
            "extra": "mean: 1.7336845574274633 msec\nrounds: 653"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 880.5043794020844,
            "unit": "iter/sec",
            "range": "stddev: 0.000016337934462115295",
            "extra": "mean: 1.1357126930805959 msec\nrounds: 896"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 578.6680665098254,
            "unit": "iter/sec",
            "range": "stddev: 0.000014022336077230954",
            "extra": "mean: 1.7281064186440995 msec\nrounds: 590"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2255.767448723413,
            "unit": "iter/sec",
            "range": "stddev: 0.000011982819322461528",
            "extra": "mean: 443.3081080968348 usec\nrounds: 2322"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 614.5479262281768,
            "unit": "iter/sec",
            "range": "stddev: 0.00007579007739677291",
            "extra": "mean: 1.6272123903135713 msec\nrounds: 702"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 371.3201290936271,
            "unit": "iter/sec",
            "range": "stddev: 0.0008869699205977145",
            "extra": "mean: 2.69309396837965 msec\nrounds: 759"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 90.09870722286242,
            "unit": "iter/sec",
            "range": "stddev: 0.00005017927249792349",
            "extra": "mean: 11.098938384614817 msec\nrounds: 91"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 36.21809685134811,
            "unit": "iter/sec",
            "range": "stddev: 0.00011511905637538039",
            "extra": "mean: 27.610506540538392 msec\nrounds: 37"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3239.612370954339,
            "unit": "iter/sec",
            "range": "stddev: 0.000009266988138476616",
            "extra": "mean: 308.6789052189647 usec\nrounds: 3334"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 95.51435585938063,
            "unit": "iter/sec",
            "range": "stddev: 0.00006155513856338509",
            "extra": "mean: 10.469630360824846 msec\nrounds: 97"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 53.43500213072347,
            "unit": "iter/sec",
            "range": "stddev: 0.0002559157245274054",
            "extra": "mean: 18.714325070177757 msec\nrounds: 57"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2701.5090789290725,
            "unit": "iter/sec",
            "range": "stddev: 0.000008461644520262546",
            "extra": "mean: 370.1634792937354 usec\nrounds: 2777"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1721.4484992138807,
            "unit": "iter/sec",
            "range": "stddev: 0.000015662672240138525",
            "extra": "mean: 580.9061383228493 usec\nrounds: 1764"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 12.795386271796916,
            "unit": "iter/sec",
            "range": "stddev: 0.05373523063370638",
            "extra": "mean: 78.15317011602536 msec\nrounds: 181"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 38.00986378738763,
            "unit": "iter/sec",
            "range": "stddev: 0.013943694108831573",
            "extra": "mean: 26.308960368645636 msec\nrounds: 236"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 13.644687426319214,
            "unit": "iter/sec",
            "range": "stddev: 0.04073528013512834",
            "extra": "mean: 73.28859714815465 msec\nrounds: 54"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 37.093204529011395,
            "unit": "iter/sec",
            "range": "stddev: 0.016514381775975986",
            "extra": "mean: 26.959115899999375 msec\nrounds: 160"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.7266118124654054,
            "unit": "iter/sec",
            "range": "stddev: 3.4670078347507918",
            "extra": "mean: 1.3762506786216206 sec\nrounds: 37"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.4468318471386477,
            "unit": "iter/sec",
            "range": "stddev: 0.5386482699223433",
            "extra": "mean: 290.1214925323786 msec\nrounds: 139"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 26.878108003503563,
            "unit": "iter/sec",
            "range": "stddev: 0.024334177315324414",
            "extra": "mean: 37.20499969230163 msec\nrounds: 78"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 87.99275488310215,
            "unit": "iter/sec",
            "range": "stddev: 0.003371994457187099",
            "extra": "mean: 11.364572018781478 msec\nrounds: 213"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.2281849316046927,
            "unit": "iter/sec",
            "range": "stddev: 5.17278470013061",
            "extra": "mean: 4.3824103237999905 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 44.26523751567014,
            "unit": "iter/sec",
            "range": "stddev: 0.0053324919804100136",
            "extra": "mean: 22.591090799998405 msec\nrounds: 60"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.19213825973185136,
            "unit": "iter/sec",
            "range": "stddev: 6.964966679128201",
            "extra": "mean: 5.204585496900006 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 7.848594469054621,
            "unit": "iter/sec",
            "range": "stddev: 0.0815921108195562",
            "extra": "mean: 127.4113478461389 msec\nrounds: 13"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "64c3b518043adcdff1dcbce982b2634a0896df3b",
          "message": "Package robot meshes in `roboplan_example_models_data` wheel (#430)",
          "timestamp": "2026-12-22T14:22:04-05:00",
          "tree_id": "05263d809880a4f46d1ce699a294f7f45a34a25c",
          "url": "https://github.com/open-planning/roboplan/commit/64c3b518043adcdff1dcbce982b2634a0896df3b"
        },
        "date": 1797968483533,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 1028.2766077901024,
            "unit": "iter/sec",
            "range": "stddev: 0.00003401131635449921",
            "extra": "mean: 972.5009714546824 usec\nrounds: 1121"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 651.2545257237452,
            "unit": "iter/sec",
            "range": "stddev: 0.00003555788690555144",
            "extra": "mean: 1.5354979666186437 msec\nrounds: 689"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4407.227670560033,
            "unit": "iter/sec",
            "range": "stddev: 0.0000072409093043637095",
            "extra": "mean: 226.90000942767915 usec\nrounds: 4667"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 242.00223871915958,
            "unit": "iter/sec",
            "range": "stddev: 0.0013231281686017671",
            "extra": "mean: 4.132193178429588 msec\nrounds: 510"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 460.5276791936638,
            "unit": "iter/sec",
            "range": "stddev: 0.00009524143686748037",
            "extra": "mean: 2.171422142857724 msec\nrounds: 553"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 714.4941877367456,
            "unit": "iter/sec",
            "range": "stddev: 0.000025177749217985364",
            "extra": "mean: 1.399591511258659 msec\nrounds: 755"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 466.0019025906987,
            "unit": "iter/sec",
            "range": "stddev: 0.00008537670108982254",
            "extra": "mean: 2.1459139854163327 msec\nrounds: 480"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1821.2902189404788,
            "unit": "iter/sec",
            "range": "stddev: 0.000016012360651417217",
            "extra": "mean: 549.0613135679947 usec\nrounds: 1872"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 494.17191726439324,
            "unit": "iter/sec",
            "range": "stddev: 0.00010960716790114421",
            "extra": "mean: 2.0235872680417355 msec\nrounds: 582"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 289.5695342110077,
            "unit": "iter/sec",
            "range": "stddev: 0.0011891149349707393",
            "extra": "mean: 3.453401970358199 msec\nrounds: 641"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 68.8190780217415,
            "unit": "iter/sec",
            "range": "stddev: 0.00029392529160095725",
            "extra": "mean: 14.530854361113022 msec\nrounds: 72"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 29.425193873944224,
            "unit": "iter/sec",
            "range": "stddev: 0.0009657716088980671",
            "extra": "mean: 33.984482966669326 msec\nrounds: 30"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2533.770716021482,
            "unit": "iter/sec",
            "range": "stddev: 0.000020055175236868294",
            "extra": "mean: 394.6687021350522 usec\nrounds: 2622"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 77.0489425867371,
            "unit": "iter/sec",
            "range": "stddev: 0.00018192595418493163",
            "extra": "mean: 12.978763451221406 msec\nrounds: 82"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 41.91894061141135,
            "unit": "iter/sec",
            "range": "stddev: 0.0006204027241862907",
            "extra": "mean: 23.855564702123598 msec\nrounds: 47"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2110.094467580313,
            "unit": "iter/sec",
            "range": "stddev: 0.000014490690268725418",
            "extra": "mean: 473.9124315826105 usec\nrounds: 2229"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1376.888873183248,
            "unit": "iter/sec",
            "range": "stddev: 0.000018052084014587638",
            "extra": "mean: 726.2750244237841 usec\nrounds: 1474"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 9.333148934241635,
            "unit": "iter/sec",
            "range": "stddev: 0.0799056277594179",
            "extra": "mean: 107.14497401098797 msec\nrounds: 91"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 29.156676322645264,
            "unit": "iter/sec",
            "range": "stddev: 0.017666495133162062",
            "extra": "mean: 34.297462060973146 msec\nrounds: 246"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 11.660113430283825,
            "unit": "iter/sec",
            "range": "stddev: 0.03158659407188839",
            "extra": "mean: 85.76245899999435 msec\nrounds: 16"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 26.716531447356015,
            "unit": "iter/sec",
            "range": "stddev: 0.022179373377968346",
            "extra": "mean: 37.43000853125208 msec\nrounds: 96"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.3845537716176052,
            "unit": "iter/sec",
            "range": "stddev: 4.707067681410408",
            "extra": "mean: 2.6004165705970137 sec\nrounds: 67"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.732350205459663,
            "unit": "iter/sec",
            "range": "stddev: 0.5274778854100418",
            "extra": "mean: 267.9276983540304 msec\nrounds: 161"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 23.60956809581539,
            "unit": "iter/sec",
            "range": "stddev: 0.020916076995381755",
            "extra": "mean: 42.35570917441908 msec\nrounds: 86"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 70.79726506820985,
            "unit": "iter/sec",
            "range": "stddev: 0.004823157183133498",
            "extra": "mean: 14.124839413451166 msec\nrounds: 208"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.7142427803869327,
            "unit": "iter/sec",
            "range": "stddev: 3.13828210754621",
            "extra": "mean: 1.4000841554999852 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 34.675596555952,
            "unit": "iter/sec",
            "range": "stddev: 0.008567535782268732",
            "extra": "mean: 28.83872519356417 msec\nrounds: 62"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.2823253864207032,
            "unit": "iter/sec",
            "range": "stddev: 4.767857082962203",
            "extra": "mean: 3.54201233079998 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 4.815212152746106,
            "unit": "iter/sec",
            "range": "stddev: 0.08737940211455132",
            "extra": "mean: 207.67516949999845 msec\nrounds: 10"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "ce948174ac141d5da8b81d2378416bd6075e33f6",
          "message": "Addendum to expectations for AI-generated code submissions (#441)",
          "timestamp": "2026-12-25T18:38:39-05:00",
          "tree_id": "1c4ae4357a3877952a2b739787b0796f1438b919",
          "url": "https://github.com/open-planning/roboplan/commit/ce948174ac141d5da8b81d2378416bd6075e33f6"
        },
        "date": 1798243138529,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 1405.781727396953,
            "unit": "iter/sec",
            "range": "stddev: 0.00001645022635502603",
            "extra": "mean: 711.3479856162821 usec\nrounds: 1460"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 923.8327496789744,
            "unit": "iter/sec",
            "range": "stddev: 0.00002739935679253752",
            "extra": "mean: 1.0824470125653083 msec\nrounds: 955"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 5941.941547400636,
            "unit": "iter/sec",
            "range": "stddev: 0.000005801893674973588",
            "extra": "mean: 168.29515942267392 usec\nrounds: 6097"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 335.38965050422155,
            "unit": "iter/sec",
            "range": "stddev: 0.0009636314666040232",
            "extra": "mean: 2.981606613372266 msec\nrounds: 688"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 595.6655454719181,
            "unit": "iter/sec",
            "range": "stddev: 0.0002431106307737009",
            "extra": "mean: 1.6787944301994946 msec\nrounds: 702"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 951.2649295074589,
            "unit": "iter/sec",
            "range": "stddev: 0.00008443924353233958",
            "extra": "mean: 1.0512318587396834 msec\nrounds: 984"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 646.3656403601244,
            "unit": "iter/sec",
            "range": "stddev: 0.000019999837872325414",
            "extra": "mean: 1.547111940298756 msec\nrounds: 670"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 2348.9874456601756,
            "unit": "iter/sec",
            "range": "stddev: 0.00007348284841614708",
            "extra": "mean: 425.7153446467029 usec\nrounds: 2475"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 659.955937276312,
            "unit": "iter/sec",
            "range": "stddev: 0.00007675116707813498",
            "extra": "mean: 1.5152526759999696 msec\nrounds: 750"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 384.8426966355184,
            "unit": "iter/sec",
            "range": "stddev: 0.000988159813832332",
            "extra": "mean: 2.5984642783726577 msec\nrounds: 934"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 91.81968100776186,
            "unit": "iter/sec",
            "range": "stddev: 0.00015123902768182597",
            "extra": "mean: 10.890911284210043 msec\nrounds: 95"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 37.42947663597931,
            "unit": "iter/sec",
            "range": "stddev: 0.0003186552704826076",
            "extra": "mean: 26.716911105263595 msec\nrounds: 38"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 3355.5217207115875,
            "unit": "iter/sec",
            "range": "stddev: 0.000005585234900348773",
            "extra": "mean: 298.01624999999564 usec\nrounds: 3484"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 102.74250208835225,
            "unit": "iter/sec",
            "range": "stddev: 0.001214086193076826",
            "extra": "mean: 9.733070342593576 msec\nrounds: 108"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 58.60858892991493,
            "unit": "iter/sec",
            "range": "stddev: 0.0007969993013467599",
            "extra": "mean: 17.06234560937503 msec\nrounds: 64"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2784.024709027232,
            "unit": "iter/sec",
            "range": "stddev: 0.00000985186394475547",
            "extra": "mean: 359.1922143354147 usec\nrounds: 2874"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1874.4523968242077,
            "unit": "iter/sec",
            "range": "stddev: 0.00002101564743008504",
            "extra": "mean: 533.4891415190114 usec\nrounds: 1922"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 13.929128647463964,
            "unit": "iter/sec",
            "range": "stddev: 0.05452047746682319",
            "extra": "mean: 71.79199972297386 msec\nrounds: 296"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 42.613128957622926,
            "unit": "iter/sec",
            "range": "stddev: 0.013011607595593359",
            "extra": "mean: 23.466946090592423 msec\nrounds: 287"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 11.74336413076341,
            "unit": "iter/sec",
            "range": "stddev: 0.05238128239486911",
            "extra": "mean: 85.15447437930993 msec\nrounds: 29"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 40.881653710548704,
            "unit": "iter/sec",
            "range": "stddev: 0.01304068145680143",
            "extra": "mean: 24.46085002040829 msec\nrounds: 245"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.25644562260190334,
            "unit": "iter/sec",
            "range": "stddev: 6.185988428431334",
            "extra": "mean: 3.899462154409096 sec\nrounds: 44"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.465486824926602,
            "unit": "iter/sec",
            "range": "stddev: 0.49667211170532777",
            "extra": "mean: 288.55974658659386 msec\nrounds: 179"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 30.97939997095941,
            "unit": "iter/sec",
            "range": "stddev: 0.016635105351487142",
            "extra": "mean: 32.27951480459325 msec\nrounds: 87"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 101.91995838057564,
            "unit": "iter/sec",
            "range": "stddev: 0.003228172318929103",
            "extra": "mean: 9.811620961087288 msec\nrounds: 257"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.24421217894783095,
            "unit": "iter/sec",
            "range": "stddev: 6.594631976126765",
            "extra": "mean: 4.094799875699982 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 52.91238980150407,
            "unit": "iter/sec",
            "range": "stddev: 0.006499989652948618",
            "extra": "mean: 18.8991652758722 msec\nrounds: 87"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.30072131569613586,
            "unit": "iter/sec",
            "range": "stddev: 4.79702817104403",
            "extra": "mean: 3.325337938500013 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 7.046777813842064,
            "unit": "iter/sec",
            "range": "stddev: 0.06674383941773987",
            "extra": "mean: 141.90883073334436 msec\nrounds: 15"
          }
        ]
      },
      {
        "commit": {
          "author": {
            "email": "4603398+sea-bass@users.noreply.github.com",
            "name": "Sebastian Castro",
            "username": "sea-bass"
          },
          "committer": {
            "email": "noreply@github.com",
            "name": "GitHub",
            "username": "web-flow"
          },
          "distinct": true,
          "id": "94b8f0ea432b391837d47d36ccf1170bc52c153e",
          "message": "Floating joints support and humanoid example (#429)",
          "timestamp": "2027-01-01T18:43:37-05:00",
          "tree_id": "2133f6c9adfb497ff7f24c0af3062c38f089bdaf",
          "url": "https://github.com/open-planning/roboplan/commit/94b8f0ea432b391837d47d36ccf1170bc52c153e"
        },
        "date": 1798848054512,
        "tool": "pytest",
        "benches": [
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.Bounded]",
            "value": 1090.961383109971,
            "unit": "iter/sec",
            "range": "stddev: 0.00008028754036720615",
            "extra": "mean: 916.6227287984567 usec\nrounds: 1132"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[ur5-CartesianSpeedMode.TimeOptimal]",
            "value": 692.3088050106991,
            "unit": "iter/sec",
            "range": "stddev: 0.00004849488812732826",
            "extra": "mean: 1.4444421228826432 msec\nrounds: 708"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[so101]",
            "value": 4718.91457392443,
            "unit": "iter/sec",
            "range": "stddev: 0.000009122323237387238",
            "extra": "mean: 211.91313899297006 usec\nrounds: 4806"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-no_obstacles]",
            "value": 253.84387233521397,
            "unit": "iter/sec",
            "range": "stddev: 0.0012601624161384646",
            "extra": "mean: 3.939429346080287 msec\nrounds: 523"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-no_obstacles]",
            "value": 483.59917956249814,
            "unit": "iter/sec",
            "range": "stddev: 0.00008793712342006267",
            "extra": "mean: 2.067828156583472 msec\nrounds: 562"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.Bounded]",
            "value": 752.4512578627036,
            "unit": "iter/sec",
            "range": "stddev: 0.000052339986601821305",
            "extra": "mean: 1.3289897379405609 msec\nrounds: 767"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[franka-CartesianSpeedMode.TimeOptimal]",
            "value": 484.79245696218385,
            "unit": "iter/sec",
            "range": "stddev: 0.00007428816894031554",
            "extra": "mean: 2.0627383649205684 msec\nrounds: 496"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[kinova]",
            "value": 1946.716668403953,
            "unit": "iter/sec",
            "range": "stddev: 0.000008870008873236337",
            "extra": "mean: 513.68543570332 usec\nrounds: 1983"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[dual-with_obstacles]",
            "value": 526.7651408860582,
            "unit": "iter/sec",
            "range": "stddev: 0.00009760588277001431",
            "extra": "mean: 1.8983792251665048 msec\nrounds: 604"
          },
          {
            "name": "benchmarks/test_benchmark_scene.py::test_benchmark_has_collisions[so101-with_obstacles]",
            "value": 309.78889879507466,
            "unit": "iter/sec",
            "range": "stddev: 0.001089009248418494",
            "extra": "mean: 3.228004631184347 msec\nrounds: 667"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.Bounded]",
            "value": 75.77266619018505,
            "unit": "iter/sec",
            "range": "stddev: 0.0003365732140862246",
            "extra": "mean: 13.197371166669223 msec\nrounds: 78"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[stretch-CartesianSpeedMode.TimeOptimal]",
            "value": 30.06162537198429,
            "unit": "iter/sec",
            "range": "stddev: 0.0005885133206733712",
            "extra": "mean: 33.265001064511395 msec\nrounds: 31"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[ur5]",
            "value": 2700.3199469155065,
            "unit": "iter/sec",
            "range": "stddev: 0.00001810625994261496",
            "extra": "mean: 370.3264871047113 usec\nrounds: 2753"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.Bounded]",
            "value": 82.04178571959346,
            "unit": "iter/sec",
            "range": "stddev: 0.00006956487972450968",
            "extra": "mean: 12.18891070238098 msec\nrounds: 84"
          },
          {
            "name": "benchmarks/test_benchmark_cartesian_planning.py::test_benchmark_cartesian_planning[tiago_pro-CartesianSpeedMode.TimeOptimal]",
            "value": 44.08537935697516,
            "unit": "iter/sec",
            "range": "stddev: 0.0003386881983815284",
            "extra": "mean: 22.68325722917434 msec\nrounds: 48"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[franka]",
            "value": 2277.1473080735677,
            "unit": "iter/sec",
            "range": "stddev: 0.000009065449486659685",
            "extra": "mean: 439.1459421419623 usec\nrounds: 2316"
          },
          {
            "name": "benchmarks/test_benchmark_oink.py::test_benchmark_oink_solve[dual]",
            "value": 1475.6019503501955,
            "unit": "iter/sec",
            "range": "stddev: 0.000012791859041567384",
            "extra": "mean: 677.6895352860413 usec\nrounds: 1502"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[so101]",
            "value": 10.037414695075507,
            "unit": "iter/sec",
            "range": "stddev: 0.07331772915122049",
            "extra": "mean: 99.62724769064425 msec\nrounds: 278"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[so101]",
            "value": 30.518591859275652,
            "unit": "iter/sec",
            "range": "stddev: 0.01773586124739816",
            "extra": "mean: 32.76691154726608 msec\nrounds: 201"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[kinova]",
            "value": 10.180967368041216,
            "unit": "iter/sec",
            "range": "stddev: 0.05312258449557594",
            "extra": "mean: 98.22249338889657 msec\nrounds: 36"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[kinova]",
            "value": 30.2431944053764,
            "unit": "iter/sec",
            "range": "stddev: 0.01791663191949871",
            "extra": "mean: 33.065290213596874 msec\nrounds: 206"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[ur5]",
            "value": 0.5147420640204952,
            "unit": "iter/sec",
            "range": "stddev: 3.9922464706746337",
            "extra": "mean: 1.9427205777381031 sec\nrounds: 42"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[ur5]",
            "value": 3.3068152492235994,
            "unit": "iter/sec",
            "range": "stddev: 0.4818754953027229",
            "extra": "mean: 302.4057664651172 msec\nrounds: 86"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[franka]",
            "value": 23.152328507481545,
            "unit": "iter/sec",
            "range": "stddev: 0.02615818898442307",
            "extra": "mean: 43.19219985483774 msec\nrounds: 62"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[franka]",
            "value": 76.09581674178214,
            "unit": "iter/sec",
            "range": "stddev: 0.0040858916614318",
            "extra": "mean: 13.14132685366037 msec\nrounds: 164"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[dual]",
            "value": 0.26692174511530675,
            "unit": "iter/sec",
            "range": "stddev: 4.116239123093859",
            "extra": "mean: 3.7464163871999743 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[dual]",
            "value": 30.122286442197776,
            "unit": "iter/sec",
            "range": "stddev: 0.046183934542251316",
            "extra": "mean: 33.19801111110602 msec\nrounds: 72"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt[tiago_pro]",
            "value": 0.1444211822174889,
            "unit": "iter/sec",
            "range": "stddev: 4.844572845076387",
            "extra": "mean: 6.924192037800003 sec\nrounds: 10"
          },
          {
            "name": "benchmarks/test_benchmark_rrt.py::test_benchmark_rrt_connect[tiago_pro]",
            "value": 5.641455475090791,
            "unit": "iter/sec",
            "range": "stddev: 0.09617607406195551",
            "extra": "mean: 177.259220499991 msec\nrounds: 10"
          }
        ]
      }
    ]
  }
}