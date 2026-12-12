  ring buffer graphing
(c) s. walker 2026
released under GNU v3 


  It doesn't make since to store graphing data that can't be used.
  So instead we store data into several equal size ring buffers.  Each
  holds a number of data points equal to the display width (128).  Each 
  level of ring buffer gets data pushed into it less often. Ring buffer 
  0 (rb[0]) gets data pushed every cycle, rb[1] gets every other cycle, 
  rb[2] gets every forth cycle, and so on...

  This means that you can store large amounts of graph data in a small
  amount memory.  The fastest my esp32-s3 can store store and display is
  about 16ms per sample.  That's around 51 frames per second.

  With a cycle time of 0.016 sec and a data size of 2 bytes:

  number of buffers 1, (seconds 2, mins 0, hours 0) bytes = 256
  number of buffers 2, (seconds 4, mins 0, hours 0) bytes = 512
  number of buffers 3, (seconds 8, mins 0, hours 0) bytes = 768
  number of buffers 4, (seconds 16, mins 0, hours 0) bytes = 1024
  number of buffers 5, (seconds 33, mins 1, hours 0) bytes = 1280
  number of buffers 6, (seconds 66, mins 1, hours 0) bytes = 1536
  number of buffers 7, (seconds 131, mins 2, hours 0) bytes = 1792
  number of buffers 8, (seconds 262, mins 4, hours 0) bytes = 2048
  number of buffers 9, (seconds 524, mins 9, hours 0) bytes = 2304
  number of buffers 10, (seconds 1049, mins 17, hours 0) bytes = 2560
  number of buffers 11, (seconds 2097, mins 35, hours 1) bytes = 2816
  number of buffers 12, (seconds 4194, mins 70, hours 1) bytes = 3072
  number of buffers 13, (seconds 8389, mins 140, hours 2) bytes = 3328
  number of buffers 14, (seconds 16777, mins 280, hours 5) bytes = 3584
  number of buffers 15, (seconds 33554, mins 559, hours 9) bytes = 3840
  number of buffers 16, (seconds 67109, mins 1118, hours 19) bytes = 4096
  number of buffers 17, (seconds 134218, mins 2237, hours 37) bytes = 4352
  number of buffers 18, (seconds 268435, mins 4474, hours 75) bytes = 4608
  number of buffers 19, (seconds 536871, mins 8948, hours 149) bytes = 4864
  number of buffers 20, (seconds 1073742, mins 17896, hours 298) bytes = 5120

  That's sampleing and storing as fast at posible, (0.016 seconds / sample). If
  instead, you sampled at a rate of once per second at 20 buffers you would 
  have a graph history of 18,641 hours using only 5kB of memory.



