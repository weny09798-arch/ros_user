#!/bin/bash

rostopic echo  /mavros/battery | grep percentage
