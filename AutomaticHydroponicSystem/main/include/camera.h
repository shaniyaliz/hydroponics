class Camera {
public:
    /*
        Initialize GC0307 camera.
        Configures:
          - I2C registers
          - output resolution
          - pixel format
          - frame timing
          - camera clock
        Returns 0 on success, 1 on failure.
    */
    int init();

    /*
        Capture one frame.
        Returns 0 on success, 1 on failure.
    */
    int captureFrame();

    /*
        Configure image output format.
        Returns 0 on success, 1 on failure.
    */
    int setFormat();

    /*
        Configure camera resolution.
        Returns 0 on success, 1 on failure.
    */
    int setResolution();

    /*
        Put camera into/out of power-down mode.
        Returns 0 on success, 1 on failure.
    */
    int setPowerDown(bool enable);

    /*
            Writes commands to Camera Module via I2C
            regAddr is the register address
            start_bit is the lowest number bit of value you're trying to write to the register
            val is the value you want to write 
            length is the number of bits you are trying to replace

            Example:
            Register A7
            
            For full screen view:
            -----------------------------------------------------------------
            |   |   |   |   | 1 | 0 | 1 | 1 |   |   |   |   |   |   |   |   |
            -----------------------------------------------------------------
             15  14  13  12  11  10   9   8   7   6   5   4   3   2   1   0
            
            
            For narrow screen view:
            ---------------------------------
            |   |   |   |   | 1 | 0 | 1 | 1 |
            ---------------------------------
             15  14  13  12  11  10   9   8  
            
            ---------------------------------
            |   |   |   |   |   |   |   |   |
            ---------------------------------
              7   6   5   4   3   2   1   0


            writeCameraI2C(0xA7, 8, 11, 4);
            
            Returns 0 for success; returns 1 for failure
        */
        int writeCameraI2C(uint8_t regAddr, uint8_t start_bit, uint16_t val, uint8_t length);

        /*
            Returns value stored inside register via I2C
        */
        uint16_t readCameraI2C(uint8_t regAddr);
};