function adc = simulated_adc_value(voltage,c)
adc = (voltage-c.battery.offset)/c.battery.dividerRatio/c.battery.adcReference*c.battery.adcCounts;
end
