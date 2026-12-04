#!/usr/bin/env python3
"""Optional real Firefox UI check (Selenium/geckodriver are test-only dependencies)."""
import argparse
import json
from pathlib import Path
import tempfile
import time
from live_navigation import start_server


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results',type=Path)
    parser.add_argument('--driver',required=True)
    parser.add_argument('--firefox')
    parser.add_argument('--coop',action='store_true',help='Also check fused coverage, claims and peer trajectory')
    parser.add_argument('--team',action='store_true',help='Check both radio views and robot selection')
    parser.add_argument('--live',action='store_true',help='Require advancing frames from a running Webots mission')
    parser.add_argument('--output',type=Path,default=Path('results/rescue-ui-check'))
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    from selenium import webdriver
    from selenium.webdriver.firefox.options import Options
    from selenium.webdriver.firefox.service import Service
    from selenium.webdriver.support.ui import Select, WebDriverWait
    server=start_server(args.results, team=args.team or args.coop)
    with tempfile.TemporaryDirectory(prefix='rescue-firefox-',dir=args.output.resolve()) as profile:
        options=Options();options.add_argument('-headless');options.add_argument('--width=1400');options.add_argument('--height=1100');options.add_argument('-profile');options.add_argument(profile)
        if args.firefox:options.binary_location=args.firefox
        browser=webdriver.Firefox(service=Service(args.driver,log_output=str(args.output/'geckodriver.log')),options=options)
        try:
            browser.get('http://127.0.0.1:'+str(server.server_port)+'/')
            for _ in range(60):
                if browser.execute_script('return !!window.navigationDebug?.latest?.rescue'):break
                time.sleep(.5)
            assert browser.find_element('id','rescue-panel').is_displayed()
            assert browser.find_element('id','vision-panel').is_displayed()
            initial=browser.execute_script('return window.navigationDebug.latest.frame')
            team_mode=browser.execute_script('return !!window.NAV_TEAM')
            wait=WebDriverWait(browser,15)
            if team_mode:
                assert browser.execute_script('return window.navigationDebug.latest.overview')
                assert browser.find_element('id','team-confirmed').is_displayed()
                assert not browser.find_element('id','camera').is_displayed()
            text=browser.find_element('id','time').text
            browser.find_element('id','freeze').click();time.sleep(2)
            assert browser.find_element('id','time').text==text
            final=browser.execute_script('return window.navigationDebug.latest.frame')
            if args.live:assert final>initial,(initial,final)
            browser.find_element('id','freeze').click()
            browser.find_element('css selector','.map-layers summary').click()
            checkbox=browser.find_element('css selector','[data-layer="coverage"]');checkbox.click()
            assert not browser.execute_script('return window.navigationDebug.layers.coverage')
            checkbox.click();time.sleep(.6)
            if team_mode:
                Select(browser.find_element('id','robot-select')).select_by_value('sduog-a')
                wait.until(lambda b: b.execute_script('return window.navigationDebug.latest?.team?.id==="sduog-a"'))
                wait.until(lambda b: b.execute_script(
                    'return document.querySelector("#camera").getContext("2d").getImageData(160,120,1,1).data[3]===255'))
            assert browser.execute_script('return !!window.navigationDebug.latest.camera')
            assert browser.execute_script('return document.getElementById("camera").getContext("2d").getImageData(160,120,1,1).data[3]')==255
            team_views = {}
            if args.team or args.coop:
                browser.find_element('css selector','.radio-details summary').click()
                for own, peer in (('sduog-a','sduog-b'),('sduog-b','sduog-a')):
                    Select(browser.find_element('id','robot-select')).select_by_visible_text(own)
                    team = wait.until(lambda b: b.execute_script(
                        'const t=window.navigationDebug.latest?.team; return t?.id===arguments[0] && t.peer?.clues.length ? t : null', own))
                    assert team['peer_id'] == peer and team['received'] > 0 and team['sent'] > 0
                    assert team['peer']['fresh'] and len(team['peer']['pose']) == 3
                    assert peer in browser.find_element('id','team-clues').text
                    assert own in browser.find_element('id','team-self').text
                    if args.coop:
                        wait.until(lambda b: b.execute_script(
                            'const d=window.navigationDebug.latest; return d?.team?.cooperative && '
                            'd.rescue.received_map_cells>0 && d.rescue.received_coverage_cells>0 && '
                            'd.team.peer_trace?.length>1 && !!d.team.claim && !!d.team.peer?.claim'))
                        assert '融合地图' in browser.find_element('id','team-assignment').text
                        assert browser.find_element('id','team-confirmed-label').text == '团队确认'
                        assert browser.execute_script('return !!window.navigationDebug.latest.teamTargets')
                    team_views[own] = team
                    browser.get_full_page_screenshot_as_file(str((args.output/f'{own}-dashboard.png').resolve()))
            browser.get_full_page_screenshot_as_file(str((args.output/'dashboard.png').resolve()))
            browser.set_window_size(760,1100);time.sleep(.5)
            assert browser.execute_script('return document.body.scrollWidth<=innerWidth+2')
            browser.get_full_page_screenshot_as_file(str((args.output/'dashboard-narrow.png').resolve()))
            result=dict(passed=True,live=args.live,team_views=team_views,frames=[initial,final],camera=True,coverage_toggle=True,freeze_only_display=True,responsive=True,mission=browser.execute_script('return window.navigationDebug.latest.rescue'))
            (args.output/'check.json').write_text(json.dumps(result,indent=2)+'\n')
            print('PASS: real Firefox rescue UI, frames '+str(initial)+' -> '+str(final))
        finally:
            browser.quit();server.shutdown();server.server_close()


if __name__=='__main__':main()
