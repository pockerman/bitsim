\page bitsim_example_kalman_filter Kalman filtering

In this example we will use the \ref bitsim::estimation::KalmanFilter "bitsim::estimation::KalmanFilter" class in order to estimate 
a scalar variable. The example is taken from the 
paper <a href="https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf">An Introduction to the Kalman Filter</a> by
Greg Welch and Gary Bishop. In fact the implementation of the \ref bitsim::estimation::KalmanFilter "bitsim::estimation::KalmanFilter" follows this paper.

## The code

The Python version, `kalman_filter.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python kalman_filter.py`. It prints the same as the C++ version: both draw the noise with the same generator, std::mt19937 seeded with 42.

<div class="tabbed">

- <b class="tab-title">kalman_filter.cpp</b>
  \include kalman_filter.cpp
- <b class="tab-title">kalman_filter.py</b>
  \include kalman_filter.py
- <b class="tab-title">plot.py</b>
  \include 08_state_estimation/kalman_filter/plot.py

</div>

Both versions print the estimate after each measurement:

@code
Expected number of time steps: 50
Time: 0 solution -0.428013
Time: 1 solution -0.377099
Time: 2 solution -0.361386
Time: 3 solution -0.331115
Time: 4 solution -0.358793
Time: 5 solution -0.36398
Time: 6 solution -0.394961
Time: 7 solution -0.398973
Time: 8 solution -0.392054
Time: 9 solution -0.400081
Time: 10 solution -0.397187
Time: 11 solution -0.396843
Time: 12 solution -0.395085
Time: 13 solution -0.39697
Time: 14 solution -0.399349
Time: 15 solution -0.398655
Time: 16 solution -0.395871
Time: 17 solution -0.399416
Time: 18 solution -0.397294
Time: 19 solution -0.396367
Time: 20 solution -0.389222
Time: 21 solution -0.389145
Time: 22 solution -0.391192
Time: 23 solution -0.381165
Time: 24 solution -0.390607
Time: 25 solution -0.384812
Time: 26 solution -0.380955
Time: 27 solution -0.385648
Time: 28 solution -0.38041
Time: 29 solution -0.378699
Time: 30 solution -0.380243
Time: 31 solution -0.384844
Time: 32 solution -0.382272
Time: 33 solution -0.384854
Time: 34 solution -0.389917
Time: 35 solution -0.390787
Time: 36 solution -0.392022
Time: 37 solution -0.391221
Time: 38 solution -0.391357
Time: 39 solution -0.386446
Time: 40 solution -0.383583
Time: 41 solution -0.383972
Time: 42 solution -0.386962
Time: 43 solution -0.382425
Time: 44 solution -0.379493
Time: 45 solution -0.37018
Time: 46 solution -0.369515
Time: 47 solution -0.364147
Time: 48 solution -0.363023
Time: 49 solution -0.363215
Time: 50 solution -0.368784
@endcode

Feel free to experiment with ```MU``` and ```STD``` to see how the filter performs.

