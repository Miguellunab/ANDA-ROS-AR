"""Shared, dimensioned ChArUco board definitions."""
import cv2 as cv

DICTIONARY = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50)
SQUARES = (5, 7)
SQUARE_MM = {"compacto": 25., "grande": 40.}
MARKER_RATIO = .7


def board(square_mm):
    length = square_mm / 1000
    return cv.aruco.CharucoBoard(SQUARES, length, length*MARKER_RATIO, DICTIONARY)
