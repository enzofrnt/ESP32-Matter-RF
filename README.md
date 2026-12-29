# ESP32-Matter-RF

> [!WARNING]
> **Project discontinued and superseded by [Tweed-Irrigation](https://github.com/enzofrnt/Tweed-Irrigation).**
>
> This project was designed to bridge Matter to a custom 433 MHz radio link in order to reach devices beyond Wi-Fi coverage. With the upcoming [Tweed standard by Thread Group](https://www.threadgroup.org/tweed-by-thread-group), IP-based mesh networking will be available over Sub-GHz frequencies, addressing the original long-range connectivity need without maintaining a proprietary Matter-to-433 MHz bridge.
>
> Future development will take place in the new repository, with the goal of connecting irrigation devices to Home Assistant over Sub-GHz IPv6. Tweed is still under development; official hardware, SDK and ecosystem support remain to be confirmed.
>
> Further context:
> - [Thread Group: Tweed](https://www.threadgroup.org/tweed-by-thread-group)
> - [Silicon Labs: Sub-GHz development for Tweed](https://www.silabs.com/wireless/tweed)
> - [Experimental Sub-GHz OpenThread firmware for the ZWA-2](https://github.com/NabuCasa/silabs-firmware-builder/pull/281)
>
> This repository is retained for historical reference only.

A stable ESP32 Matter Bridge for 433MHz devices (CC1101).

Thanks to @nopnop2002 for his work on [esp-idf-cc1101](https://github.com/nopnop2002/esp-idf-cc1101).


Check [hardware](./hardware/Readme.md) folder for more details.
