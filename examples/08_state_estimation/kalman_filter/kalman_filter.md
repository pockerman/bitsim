\page bitsim_example_kalman_filter Kalman filtering

In this example we will use the \ref bitsim::estimation::KalmanFilter "bitsim::estimation::KalmanFilter" class in order to estimate 
a scalar variable. The example is taken from the 
paper <a href="https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf">An Introduction to the Kalman Filter</a> by
Greg Welch and Gary Bishop. In fact the implementation of the \ref bitsim::estimation::KalmanFilter "bitsim::estimation::KalmanFilter" follows this paper.

## The code

The Python version, `kalman_filter.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python kalman_filter.py`. It draws its noise with NumPy, so its numbers differ from the C++ version's.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include kalman_filter.cpp
- <b class="tab-title">Python</b>
  \include kalman_filter.py

</div>

The C++ version prints:

@code
[2024-12-01 15:05:58.695347] [0x00007f53a0e16000] [info]    Expected number of time steps: 50
[2024-12-01 15:05:58.695480] [0x00007f53a0e16000] [info]    Time: 0 solution -0.360215
[2024-12-01 15:05:58.695528] [0x00007f53a0e16000] [info]    Time: 1 solution -0.362008
[2024-12-01 15:05:58.695569] [0x00007f53a0e16000] [info]    Time: 2 solution -0.36261
[2024-12-01 15:05:58.695610] [0x00007f53a0e16000] [info]    Time: 3 solution -0.362912
[2024-12-01 15:05:58.695650] [0x00007f53a0e16000] [info]    Time: 4 solution -0.363094
[2024-12-01 15:05:58.695691] [0x00007f53a0e16000] [info]    Time: 5 solution -0.363215
[2024-12-01 15:05:58.695731] [0x00007f53a0e16000] [info]    Time: 6 solution -0.363302
[2024-12-01 15:05:58.695773] [0x00007f53a0e16000] [info]    Time: 7 solution -0.363368
[2024-12-01 15:05:58.695816] [0x00007f53a0e16000] [info]    Time: 8 solution -0.363419
[2024-12-01 15:05:58.695858] [0x00007f53a0e16000] [info]    Time: 9 solution -0.36346
[2024-12-01 15:05:58.695901] [0x00007f53a0e16000] [info]    Time: 10 solution -0.363493
[2024-12-01 15:05:58.695941] [0x00007f53a0e16000] [info]    Time: 11 solution -0.363521
[2024-12-01 15:05:58.695979] [0x00007f53a0e16000] [info]    Time: 12 solution -0.363545
[2024-12-01 15:05:58.696021] [0x00007f53a0e16000] [info]    Time: 13 solution -0.363566
[2024-12-01 15:05:58.696061] [0x00007f53a0e16000] [info]    Time: 14 solution -0.363583
[2024-12-01 15:05:58.696104] [0x00007f53a0e16000] [info]    Time: 15 solution -0.363599
[2024-12-01 15:05:58.696145] [0x00007f53a0e16000] [info]    Time: 16 solution -0.363613
[2024-12-01 15:05:58.696185] [0x00007f53a0e16000] [info]    Time: 17 solution -0.363626
[2024-12-01 15:05:58.696226] [0x00007f53a0e16000] [info]    Time: 18 solution -0.363637
[2024-12-01 15:05:58.696266] [0x00007f53a0e16000] [info]    Time: 19 solution -0.363647
[2024-12-01 15:05:58.696307] [0x00007f53a0e16000] [info]    Time: 20 solution -0.363656
[2024-12-01 15:05:58.696347] [0x00007f53a0e16000] [info]    Time: 21 solution -0.363664
[2024-12-01 15:05:58.696388] [0x00007f53a0e16000] [info]    Time: 22 solution -0.363672
[2024-12-01 15:05:58.696428] [0x00007f53a0e16000] [info]    Time: 23 solution -0.363679
[2024-12-01 15:05:58.696468] [0x00007f53a0e16000] [info]    Time: 24 solution -0.363686
[2024-12-01 15:05:58.696509] [0x00007f53a0e16000] [info]    Time: 25 solution -0.363692
[2024-12-01 15:05:58.696549] [0x00007f53a0e16000] [info]    Time: 26 solution -0.363697
[2024-12-01 15:05:58.696590] [0x00007f53a0e16000] [info]    Time: 27 solution -0.363703
[2024-12-01 15:05:58.696630] [0x00007f53a0e16000] [info]    Time: 28 solution -0.363708
[2024-12-01 15:05:58.696671] [0x00007f53a0e16000] [info]    Time: 29 solution -0.363712
[2024-12-01 15:05:58.696711] [0x00007f53a0e16000] [info]    Time: 30 solution -0.363717
[2024-12-01 15:05:58.696752] [0x00007f53a0e16000] [info]    Time: 31 solution -0.363721
[2024-12-01 15:05:58.696792] [0x00007f53a0e16000] [info]    Time: 32 solution -0.363725
[2024-12-01 15:05:58.696832] [0x00007f53a0e16000] [info]    Time: 33 solution -0.363728
[2024-12-01 15:05:58.696873] [0x00007f53a0e16000] [info]    Time: 34 solution -0.363732
[2024-12-01 15:05:58.696914] [0x00007f53a0e16000] [info]    Time: 35 solution -0.363735
[2024-12-01 15:05:58.696954] [0x00007f53a0e16000] [info]    Time: 36 solution -0.363738
[2024-12-01 15:05:58.696994] [0x00007f53a0e16000] [info]    Time: 37 solution -0.363741
[2024-12-01 15:05:58.697035] [0x00007f53a0e16000] [info]    Time: 38 solution -0.363744
[2024-12-01 15:05:58.697081] [0x00007f53a0e16000] [info]    Time: 39 solution -0.363746
[2024-12-01 15:05:58.697122] [0x00007f53a0e16000] [info]    Time: 40 solution -0.363749
[2024-12-01 15:05:58.697163] [0x00007f53a0e16000] [info]    Time: 41 solution -0.363751
[2024-12-01 15:05:58.697203] [0x00007f53a0e16000] [info]    Time: 42 solution -0.363754
[2024-12-01 15:05:58.697244] [0x00007f53a0e16000] [info]    Time: 43 solution -0.363756
[2024-12-01 15:05:58.697285] [0x00007f53a0e16000] [info]    Time: 44 solution -0.363758
[2024-12-01 15:05:58.697325] [0x00007f53a0e16000] [info]    Time: 45 solution -0.36376
[2024-12-01 15:05:58.697366] [0x00007f53a0e16000] [info]    Time: 46 solution -0.363762
[2024-12-01 15:05:58.697407] [0x00007f53a0e16000] [info]    Time: 47 solution -0.363764
[2024-12-01 15:05:58.697447] [0x00007f53a0e16000] [info]    Time: 48 solution -0.363766
[2024-12-01 15:05:58.697488] [0x00007f53a0e16000] [info]    Time: 49 solution -0.363768
[2024-12-01 15:05:58.697528] [0x00007f53a0e16000] [info]    Time: 50 solution -0.363769
@endcode

Feel free to experiment with ```MU``` and ```STD``` to see how the filter performs.

